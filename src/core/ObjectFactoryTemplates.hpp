/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "ObjectFactory.hpp"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/CoreOwningPtr.hpp"
#include <array>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
/** @brief template class for object ownership*/
template<class Ntype>
class GridObjectHolder: public CoreObject {
    static_assert(std::is_base_of<CoreObject, Ntype>::value,
                  "holder object must have CoreObject as base");

  private:
    std::vector<Ntype>
        objArray;  // vector of objects, this should not resize or change once created
    count_t next = 0;
    count_t objCount = 0;

  public:
    /// Allocate a fixed pool of objects held alive by owning references.
    explicit GridObjectHolder(count_t objs): CoreObject("holder_#"), objArray(objs), objCount(objs)
    {
        for (auto& so : objArray) {  // we want to add an owning reference since these objects are
                                     // held internally and should not be deleted
            // elsewhere
            so.addOwningReference();
        }
    }
    ~GridObjectHolder()
    {
        for (auto& so : objArray) {
            if ((so.getParent() != nullptr) && (so.getParent()->getID() > 0)) {
                so.getParent()->remove(&so);
            }
        }
    }
    /// Return the next unused pooled object, or nullptr when the pool is exhausted.
    Ntype* getNext()
    {
        Ntype* obj = nullptr;
        if (next < objCount) {
            obj = &(objArray[next]);
            ++next;
        }
        return obj;
    }

    /// Return the number of unused objects in this pool.
    count_t remaining() const { return objCount - next; }
    /// Find the root associated with the pool or its most recently assigned objects.
    CoreObject* getRoot() const
    {
        if (getParent()->getID() > 0) {
            return getParent();
        }
        // loop down from the most recent used to get the most recently established root object
        for (count_t pp = next; pp > 0; --pp) {
            if (objArray[pp - 1].getParent()) {
                return objArray[pp - 1].getParent()->getRoot();
            }
        }

        return nullptr;
    }
};
/** @brief template class for creating an object block of prepared objects
@details a class which contains an object holder and gives them out as requested*/
template<class Ntype>
class ObjectPrepper {
    static_assert(std::is_base_of<CoreObject, Ntype>::value,
                  "factory class must have CoreObject as base");

  private:
    CoreOwningPtr<GridObjectHolder<Ntype>> obptr;
    count_t targetprepped = 0;
    bool useBlock;

  public:
    /// Prepare a pool for objects of this type using the example object's root.
    ObjectPrepper(count_t objCount, CoreObject* example) { prepObjects(objCount, example); }
    /// Ensure the requested number of objects will be available from one or more pools.
    void prepObjects(count_t objCount, CoreObject* example)
    {
        if ((objCount == 0) || (example == nullptr)) {
            useBlock = false;
            return;
        }

        auto root = example->getRoot();
        if (root == nullptr) {
            useBlock = false;
            return;
        }

        useBlock = true;
        if ((obptr) && (obptr->getParent() != root)) {
            root->add(obptr.get());
        }

        const auto availableObjects = remaining();
        if (availableObjects >= objCount) {
            return;
        }

        const auto objectDeficit = objCount - availableObjects;
        if ((obptr) && (obptr->remaining() > 0)) {
            targetprepped = objectDeficit;
            return;
        }

        targetprepped = 0;
        obptr = makeOwningPtr<GridObjectHolder<Ntype>>(objectDeficit);
        if (!obptr) {
            root->log(root, PrintLevel::WARNING, "unable to create container object");
            useBlock = false;
        } else {
            root->add(obptr.get());
        }
    }
    /// Return a prepared or newly allocated object, optionally assigning its name.
    Ntype* getNewObject(std::string_view objName = {})
    {
        Ntype* ret = nullptr;
        if (useBlock) {
            ret = obptr->getNext();
            if (ret == nullptr) {  // means the block was used up
                if (targetprepped > 0)  // if we are scheduled for more make a new objectHolder
                {
                    auto root = obptr->getRoot();
                    if (root != nullptr) {
                        if (!isSameObject(obptr->getParent(), root)) {
                            root->add(obptr.get());
                        }
                    }
                    obptr = makeOwningPtr<GridObjectHolder<Ntype>>(targetprepped);
                    if (!obptr) {
                        if (root != nullptr) {
                            root->log(root,
                                      PrintLevel::WARNING,
                                      "unable to create container object");
                        }
                        useBlock = false;
                    } else {
                        if (root != nullptr) {
                            root->add(obptr.get());
                        }
                        ret = obptr->getNext();
                        useBlock = true;
                    }
                    targetprepped = 0;
                } else {
                    useBlock = false;
                    obptr = nullptr;
                }
            }
            if (ret) {
                if (!objName.empty()) {
                    ret->setName(std::string{objName});
                }
            }
        }
        if (ret == nullptr)  // if we fail on all counts just make a new object
        {
            ret = (objName.empty()) ? (new Ntype()) : makeNamedObject<Ntype>(std::string{objName});
        }
        return ret;
    }
    /// Return the available and scheduled object count.
    count_t remaining() { return (obptr) ? (obptr->remaining() + targetprepped) : 0; }
    /// Return the holder for the active prepared pool, if any.
    CoreObject* getHolder() const { return obptr.get(); }
};

/** @brief template class for object construction */
template<class Ntype>
class TypeFactory: public ObjectFactory {
    static_assert(std::is_base_of<CoreObject, Ntype>::value,
                  "factory class must have CoreObject as base");

  private:
    std::unique_ptr<ObjectPrepper<Ntype>> preparedObjects;

  public:
    /// Register a factory for one model name within a component category.
    TypeFactory(std::string_view component, std::string_view typeName):
        ObjectFactory(component, typeName)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        tF->registerFactory(typeName, this);
    }

    /// Register a factory for each supplied type name.
    TypeFactory(std::string_view component, std::span<const std::string_view> typeNames):
        ObjectFactory(component, typeNames)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        for (auto tname : typeNames) {
            tF->registerFactory(tname, this);
        }
    }

    /// Register a factory for a list of equivalent type names.
    TypeFactory(std::string_view component, const stringVec& typeNames):
        ObjectFactory(component, typeNames)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        for (auto tname : typeNames) {
            tF->registerFactory(tname, this);
        }
    }
    /// Register type names and select a default type in the component category.
    TypeFactory(std::string_view component,
                std::span<const std::string_view> typeNames,
                std::string_view defType): ObjectFactory(component, typeNames)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        for (auto tname : typeNames) {
            tF->registerFactory(tname, this);
        }
        tF->setDefault(defType);
    }
    /// Register a list of equivalent type names and select the default.
    TypeFactory(std::string_view component, const stringVec& typeNames, std::string_view defType):
        ObjectFactory(component, typeNames)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        for (auto tname : typeNames) {
            tF->registerFactory(tname, this);
        }
        tF->setDefault(defType);
    }

    CoreObject* makeObject() override { return makeTypeObject(); }

    CoreObject* makeObject(std::string_view objName) override { return makeTypeObject(objName); }

    /// Create an object of the registered type, using prepared storage when available.
    virtual Ntype* makeTypeObject(std::string_view objName = {})
    {
        if (preparedObjects) {
            return preparedObjects->getNewObject(objName);
        }
        if (!objName.empty()) {
            return makeNamedObject<Ntype>(std::string{objName});
        }
        return new Ntype();
    }

    virtual void prepObjects(count_t objectCount, CoreObject* obj) override
    {
        if (!preparedObjects) {
            preparedObjects = std::make_unique<ObjectPrepper<Ntype>>(objectCount, obj);
        } else {
            preparedObjects->prepObjects(objectCount, obj);
        }
    }
    virtual count_t remainingPrepped() const override
    {
        return (preparedObjects) ? preparedObjects->remaining() : 0;
    }

    /// Return the active pool holder, or nullptr without prepared storage.
    virtual CoreObject* getHolder() const
    {
        return (preparedObjects) ? preparedObjects->getHolder() : nullptr;
    }
};

/** @brief template class for inherited object factories to cascade correctly*/
template<class Ntype, class Btype>
class ChildTypeFactory: public TypeFactory<Btype> {
    static_assert(std::is_base_of<CoreObject, Btype>::value,
                  "factory class must have CoreObject as base");
    static_assert(std::is_base_of<Btype, Ntype>::value,
                  "factory class types must have parent child relationship");

  private:
    std::unique_ptr<ObjectPrepper<Ntype>> preparedObjects;

  public:
    /// Register a derived model under one name in the component category.
    ChildTypeFactory(std::string_view component, std::string_view typeName):
        TypeFactory<Btype>(component, typeName)
    {
    }

    /// Register a derived model under a span of equivalent names.
    ChildTypeFactory(std::string_view component, std::span<const std::string_view> typeNames):
        TypeFactory<Btype>(component, typeNames)
    {
    }

    /// Register a derived model under a vector of equivalent names.
    ChildTypeFactory(std::string_view component, const stringVec& typeNames):
        TypeFactory<Btype>(component, typeNames)
    {
    }
    /// Register the derived model names and select a default type.
    ChildTypeFactory(std::string_view component,
                     std::span<const std::string_view> typeNames,
                     std::string_view defType): TypeFactory<Btype>(component, typeNames, defType)
    {
    }
    /// Register the derived model names and the supplied default using a string vector.
    ChildTypeFactory(std::string_view component,
                     const stringVec& typeNames,
                     std::string_view defType): TypeFactory<Btype>(component, typeNames, defType)
    {
    }
    CoreObject* makeObject() override { return makeTypeObject(); }

    CoreObject* makeObject(std::string_view objName) override { return makeTypeObject(objName); }

    /// Construct the derived object and return it through the base-class interface.
    Btype* makeTypeObject(
        std::string_view objName = {}) override  // done this way to make sure calling
    // makeTypeObject on the parent works in the
    // correct polymorphic call
    {
        return makeDirectObject(objName);
    }

    /// Construct the registered derived object with its concrete pointer type.
    Ntype* makeDirectObject(std::string_view objName = {})  // done this way to make sure calling
    // makeTypeObject on the parent works in the
    // correct polymorphic call
    {
        if (preparedObjects) {
            return preparedObjects->getNewObject(objName);
        }
        if (!objName.empty()) {
            return makeNamedObject<Ntype>(std::string{objName});
        }
        return new Ntype();
    }

    virtual void prepObjects(count_t objectCount, CoreObject* obj) override
    {
        if (!preparedObjects) {
            preparedObjects = std::make_unique<ObjectPrepper<Ntype>>(objectCount, obj);
        } else {
            preparedObjects->prepObjects(objectCount, obj);
        }
    }
    virtual count_t remainingPrepped() const override
    {
        return (preparedObjects) ? preparedObjects->remaining() : 0;
    }

    /// Return the holder for prepared objects of the derived type.
    virtual CoreObject* getHolder() const override
    {
        return (preparedObjects) ? preparedObjects->getHolder() : nullptr;
    }
};

template<class Ntype, class argType>
/// Factory for a concrete object whose constructor also accepts a configured argument.
class TypeFactoryArg: public ObjectFactory {
    static_assert(std::is_base_of<CoreObject, Ntype>::value,
                  "factory class must have CoreObject as base");
    static_assert(!std::is_same<argType, std::string>::value, "arg type cannot be a std::string");

  public:
    argType arg;  //!< Argument supplied to each constructed object.
    /// Register one type name and store the constructor argument.
    TypeFactoryArg(std::string_view component, std::string_view typeName, const argType iArg):
        ObjectFactory(component, typeName), arg(iArg)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        tF->registerFactory(typeName, this);
    }

    /// Register multiple type names and store the constructor argument.
    TypeFactoryArg(std::string_view component,
                   std::span<const std::string_view> typeNames,
                   const argType iArg): ObjectFactory(component, typeNames), arg(iArg)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        for (auto tname : typeNames) {
            tF->registerFactory(tname, this);
        }
    }

    /// Register a list of type names and store the constructor argument.
    TypeFactoryArg(std::string_view component, const stringVec& typeNames, const argType iArg):
        ObjectFactory(component, typeNames), arg(iArg)
    {
        auto tF = CoreObjectFactory::instance()->getFactory(component);
        for (auto tname : typeNames) {
            tF->registerFactory(tname, this);
        }
    }

    CoreObject* makeObject() override { return static_cast<CoreObject*>(new Ntype(arg)); }
    CoreObject* makeObject(std::string_view objName) override
    {
        return static_cast<CoreObject*>(new Ntype(arg, std::string{objName}));
    }

    /// Construct the object with the stored argument and optional name.
    Ntype* makeTypeObject(std::string_view objName = {})
    {
        return (objName.empty()) ? (new Ntype(arg)) : (new Ntype(arg, std::string{objName}));
    }
};

/**
 * @brief template for cloneBase using an object Factory to make new objects instead of new
 * @details Declared parameters and flags are copied as in cloneBase.
 * @param[in] bobj object of class A to be cloned
 * @param[in] obj an object to clone to, or a null pointer if a new object needs to be created
 * @param[in] cfact factory making the new object
 * @return pointer to the cloned object
 */
template<class A, class B>
A* cloneBaseFactory(const A* bobj, CoreObject* obj, ObjectFactory* cfact)
{
    static_assert(std::is_base_of<B, A>::value,
                  "classes A and B must have parent child relationship");
    static_assert(std::is_base_of<CoreObject, B>::value,
                  "classes must be inherited from CoreObject");
    static_assert(std::is_base_of<CoreObject, A>::value,
                  "classes must be inherited from CoreObject");
    A* nobj;
    if (obj == nullptr) {
        auto cobj = cfact->makeObject(bobj->getName());
        nobj = dynamic_cast<A*>(cobj);
        if (nobj == nullptr) {
            // well this is just confusing what to do here
            delete cobj;
            throw(CloneFailure(bobj));
        }
    } else {
        nobj = dynamic_cast<A*>(obj);
        if (nobj == nullptr) {
            // if we can't cast the pointer clone at the next lower level
            bobj->B::clone(obj);
            return nullptr;
        }
    }
    bobj->B::clone(nobj);
    copyDeclaredParameters<A, B>(*bobj, *nobj);
    return nobj;
}

}  // namespace griddyn
