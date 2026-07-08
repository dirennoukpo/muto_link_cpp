#pragma once

/**
 * @file export.hpp
 * @brief Symbol-visibility macro (::MUTO_LINK_API) for the shared library.
 *
 * The library is built with hidden symbol visibility by default (see
 * `CXX_VISIBILITY_PRESET hidden` in CMakeLists.txt), so only the symbols we
 * explicitly mark are exported. Every public class, struct and free function
 * is annotated with ::MUTO_LINK_API.
 *
 * The macro expands differently depending on the build context:
 * - `MUTO_LINK_STATIC` defined  → nothing (static build, no import/export),
 * - Windows, building the lib   → `__declspec(dllexport)`,
 * - Windows, consuming the lib  → `__declspec(dllimport)`,
 * - GCC/Clang                   → `__attribute__((visibility("default")))`,
 * - anything else               → nothing.
 *
 * `MUTO_LINK_CPP_EXPORTS` is defined by the build system while compiling the
 * library itself; consumers must not define it.
 */

#if defined(MUTO_LINK_STATIC)
  /** @brief Public-symbol marker (empty for static builds). */
  #define MUTO_LINK_API
#elif defined(_WIN32) || defined(__CYGWIN__)
  #if defined(MUTO_LINK_CPP_EXPORTS)
    /** @brief Public-symbol marker (Windows, exporting from the DLL). */
    #define MUTO_LINK_API __declspec(dllexport)
  #else
    /** @brief Public-symbol marker (Windows, importing from the DLL). */
    #define MUTO_LINK_API __declspec(dllimport)
  #endif
#else
  #if defined(__GNUC__) || defined(__clang__)
    /** @brief Public-symbol marker (GCC/Clang default visibility). */
    #define MUTO_LINK_API __attribute__((visibility("default")))
  #else
    /** @brief Public-symbol marker (unknown compiler: no-op). */
    #define MUTO_LINK_API
  #endif
#endif
