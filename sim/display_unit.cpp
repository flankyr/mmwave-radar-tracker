// The handheld's firmware, unmodified, with its entry points renamed.
#define setup display_setup
#define loop  display_loop
#include "../cyd-display/src/main.cpp"
#undef setup
#undef loop

uint32_t sim_lostPackets() { return lostTotal; }

// One row per slot: state, id, x, y, vx, vy, alert, locked
void sim_readTracks(float* out) {
    for (int i = 0; i < radarlink::MAX_TARGETS; i++) {
        const Track& t = tracks[i];
        float r[8] = { (float)t.state, (float)t.id, t.x, t.y, t.vx, t.vy,
                       (float)t.alert, (float)(lockId && t.id == lockId && t.state != T_NONE) };
        memcpy(out + i * 8, r, sizeof r);
    }
}
