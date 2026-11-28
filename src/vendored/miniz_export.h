/* Hand-written replacement for miniz's CMake-generated miniz_export.h: this build is static,
 * nothing is dllexported, and MINIZ_EXPORT only has to exist. */
#pragma once
#ifndef MINIZ_EXPORT
#define MINIZ_EXPORT
#endif
