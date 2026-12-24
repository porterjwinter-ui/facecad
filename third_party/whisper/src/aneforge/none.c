/* The Apple Neural Engine encoder, which this copy leaves out: never there. */
#include "whisper-aneforge.h"
#include <stddef.h>
struct whisper_aneforge_context * whisper_aneforge_init(const char * dir) { (void) dir; return NULL; }
void whisper_aneforge_encode(struct whisper_aneforge_context * c, int64_t m, int64_t n, const float * mel, float * out) { (void) c; (void) m; (void) n; (void) mel; (void) out; }
void whisper_aneforge_free(struct whisper_aneforge_context * c) { (void) c; }
