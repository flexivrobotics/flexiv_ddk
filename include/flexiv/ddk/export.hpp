/**
 * @file export.hpp
 * @brief Export macros for the public flexiv::ddk API.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */
#ifndef FLEXIV_DDK_EXPORT_HPP_
#define FLEXIV_DDK_EXPORT_HPP_

// DDK_API marks the public flexiv::ddk API for export from the library.
#if defined(_WIN32)
// Windows: export the API from the DLL when building it, import it otherwise.
#if defined(FLEXIV_DDK_BUILDING)
#define DDK_API __declspec(dllexport)
#else
#define DDK_API __declspec(dllimport)
#endif
#else
// Linux/macOS: export the API explicitly.
#define DDK_API __attribute__((visibility("default")))
#endif

// DDK_HIDDEN keeps internal classes out of the library's exports; it has no effect in user code.
#if !defined(_WIN32) && defined(FLEXIV_DDK_HIDE_INTERNALS)
#define DDK_HIDDEN __attribute__((visibility("hidden")))
#else
#define DDK_HIDDEN
#endif

#endif /* FLEXIV_DDK_EXPORT_HPP_ */
