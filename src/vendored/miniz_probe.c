// Reports what miniz_tinfl.c itself thinks the decompressor struct looks like.
//
// The push decoder allocates that struct from PSRAM and hands it to tinfl_decompress(). A layout
// disagreement between the C implementation and the C++ caller is invisible at compile time, so the
// only way to catch it is to ask both sides at runtime - see the `haier ws` probe output.
#include "miniz.h"

size_t miniz_tinfl_state_size(void) { return sizeof(tinfl_decompressor); }
size_t miniz_tinfl_bitbuf_size(void) { return sizeof(tinfl_bit_buf_t); }
