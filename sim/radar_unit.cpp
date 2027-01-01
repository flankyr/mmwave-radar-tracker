// The radar node's firmware, unmodified, with its entry points renamed.
#define setup radar_setup
#define loop  radar_loop
#include "../radar-unit/src/main.cpp"
#undef setup
#undef loop

uint32_t sim_goodFrames() { return parser.goodFrames; }
uint32_t sim_badFrames()  { return parser.badFrames; }
