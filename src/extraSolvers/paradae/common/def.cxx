/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "def.h"

#include "../math/IVander.h"
#include "../math/IVanderExt.h"
#include "../math/SVector.h"
#include <string>
namespace griddyn::paradae {

using namespace std;

/// Mathematical constant pi.
const Real pi = 3.14159265358979323846;
/// Dummy vector used as a default argument.
SVector dummy;

#ifdef VEXT
/// Extended inverse Vandermonde matrix of order two.
const IVanderExt iVan_2 = IVanderExt(2);
/// Extended inverse Vandermonde matrix of order three.
const IVanderExt iVan_3 = IVanderExt(3);
/// Extended inverse Vandermonde matrix of order four.
const IVanderExt iVan_4 = IVanderExt(4);
/// Extended inverse Vandermonde matrix of order five.
const IVanderExt iVan_5 = IVanderExt(5);
/// Extended inverse Vandermonde matrix of order six.
const IVanderExt iVan_6 = IVanderExt(6);
#else
const IVander iVan_2 = IVander(2);
const IVander iVan_3 = IVander(3);
const IVander iVan_4 = IVander(4);
const IVander iVan_5 = IVander(5);
const IVander iVan_6 = IVander(6);
#endif
/// Shared integer used for diagnostic output.
int debug_int = 0;

/// Allocate a diagnostic string from a C string.
string& SSS_debug(const char* s)
{
    return *(new string(s));
}

#ifdef CHECK_MEM_ALLOC
size_t total_mem = 0;
size_t current_mem = 0;
size_t max_mem = 0;

void* operator new(size_t size)
{
    current_mem += size;
    total_mem += size;
    max_mem = (max_mem < current_mem) ? current_mem : max_mem;
    size_t* p = (size_t*)malloc(size + sizeof(size_t));
    if (!p) throw bad_alloc();
    p[0] = size;
    return (void*)(&p[1]);
}

void* operator new[](size_t size)
{
    current_mem += size;
    total_mem += size;
    max_mem = (max_mem < current_mem) ? current_mem : max_mem;
    size_t* p = (size_t*)malloc(size + sizeof(size_t));
    if (!p) throw bad_alloc();
    p[0] = size;
    return (void*)(&p[1]);
}

void* operator new(size_t size, const nothrow_t&)
{
    current_mem += size;
    total_mem += size;
    max_mem = (max_mem < current_mem) ? current_mem : max_mem;
    size_t* p = (size_t*)malloc(size + sizeof(size_t));
    p[0] = size;
    return (void*)(&p[1]);
}

void* operator new[](size_t size, const nothrow_t&)
{
    current_mem += size;
    total_mem += size;
    max_mem = (max_mem < current_mem) ? current_mem : max_mem;
    size_t* p = (size_t*)malloc(size + sizeof(size_t));
    p[0] = size;
    return (void*)(&p[1]);
}

void operator delete(void* ptr) noexcept
{
    size_t* p = (size_t*)ptr;
    current_mem -= p[-1];
    free((void*)(&p[-1]));
}

void operator delete[](void* ptr) noexcept
{
    size_t* p = (size_t*)ptr;
    current_mem -= p[-1];
    free((void*)(&p[-1]));
}

void operator delete(void* ptr, const nothrow_t&)
{
    size_t* p = (size_t*)ptr;
    current_mem -= p[-1];
    free((void*)(&p[-1]));
}

void operator delete[](void* ptr, const nothrow_t&)
{
    size_t* p = (size_t*)ptr;
    current_mem -= p[-1];
    free((void*)(&p[-1]));
}
#endif

}  // namespace griddyn::paradae
