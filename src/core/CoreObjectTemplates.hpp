/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "CoreObject.h"
#include "ModelDescription.h"
#include <memory>
#include <string>
#include <type_traits>
namespace griddyn {
/** @brief construct a model with the given object name
@details Models normally take the object name as their string constructor argument.  A model whose
string argument means something else, such as a function or file name, declares
`static constexpr bool stringConstructorSetsName = false;` and is named after construction.
@param[in] objName the name for the new object
@return a pointer to the new object, owned by the caller
*/
template<class A>
A* makeNamedObject(const std::string& objName)
{
    if constexpr (requires { requires !A::stringConstructorSetsName; }) {
        auto object = std::make_unique<A>();
        object->setName(objName);
        return object.release();
    } else {
        return new A(objName);
    }
}

/** @brief copy the parameters and flags declared between a class and the parent it clones through
@details The model descriptions of class A and of any intermediate class below B are copied.
Settings declared by B and above belong to the parent's clone method.
@param[in] original the object to copy from
@param[in,out] target the object receiving the settings
*/
template<class A, class B>
void copyDeclaredParameters(const A& original, A& target)
{
    const auto* parentDescription = &original.B::getModelDescription();
    for (const auto* description = &original.A::getModelDescription();
         description != nullptr && description != parentDescription;
         description = description->parent()) {
        description->copyParameters(original, target);
    }
}

/**
* @brief clone an object through its existing class hierarchy
@details Parameters and flags declared in the model descriptions of A, and of any class between A
and B, are copied automatically.  The calling clone method only copies undeclared members.
@tparam A child class of the original object
@tparam B class of the parent object
* @param[in] originalObject of class A to be cloned
* @param[in] obj pointer of an object to clone to or a null pointer if a new object needs to be
created
* @return pointer to the cloned object
*/
template<class A, class B>
A* cloneBase(const A* originalObject, CoreObject* obj)
{
    static_assert(std::is_base_of<B, A>::value,
                  "classes A and B must have parent child relationship");
    static_assert(std::is_base_of<CoreObject, B>::value,
                  "classes must be inherited from CoreObject");
    static_assert(std::is_base_of<CoreObject, A>::value,
                  "classes must be inherited from CoreObject");
    A* clonedObject;
    if (obj == nullptr) {
        clonedObject = makeNamedObject<A>(originalObject->getName());
    } else {
        clonedObject = dynamic_cast<A*>(obj);
        if (clonedObject == nullptr) {
            // if we can't cast the pointer clone at the next lower level
            originalObject->B::clone(obj);
            return nullptr;
        }
    }
    // clone everything in the parent object and above
    originalObject->B::clone(clonedObject);
    copyDeclaredParameters<A, B>(*originalObject, *clonedObject);
    return clonedObject;
}

/** @brief complete clone method for a model whose settings are all in its model description
@tparam A child class of the original object
@tparam B class of the parent object
@param[in] originalObject of class A to be cloned
@param[in] obj pointer of an object to clone to or a null pointer if a new object needs to be
created
@return pointer to the cloned object, or obj if it is not of class A
*/
template<class A, class B>
CoreObject* cloneModel(const A* originalObject, CoreObject* obj)
{
    auto* clonedObject = cloneBase<A, B>(originalObject, obj);
    return (clonedObject != nullptr) ? clonedObject : obj;
}

}  // namespace griddyn
