// Minimal miniz shim: this firmware only needs raw-DEFLATE inflate (tinfl).
//
// Vendored from richgel999/miniz @ master (public domain / MIT, see miniz_tinfl.c). The upstream
// miniz.h pulls in tdef/zip as well; this shim keeps exactly what the Haier push decoder needs so
// the flash cost stays ~6 KB instead of ~40 KB:
//   miniz_common.h - mz_* types and MZ_MALLOC/MZ_FREE
//   miniz_tinfl.h  - tinfl_decompressor + tinfl_decompress()
//   miniz_tinfl.c  - the implementation
//
// MINIZ_NO_MALLOC is deliberate: the decoder state (~11 KB) and the output buffer live in PSRAM
// (see haier_gw.c), so nothing in this path may silently malloc from the internal heap.
// MINIZ_NO_STDIO / MINIZ_NO_TIME drop FILE and time_t from the types.
#pragma once

#define MINIZ_NO_STDIO
#define MINIZ_NO_TIME
#define MINIZ_NO_MALLOC

#include "miniz_export.h"
#include "miniz_common.h"
#include "miniz_tinfl.h"
