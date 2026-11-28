/* Minimal SDL2 audio surface for the single-threaded mic policy fixture.
 * No audio library or physical device is opened. Production uses real SDL2. */
#ifndef TEST_GUI_MIC_SDL_H
#define TEST_GUI_MIC_SDL_H
#include <stdint.h>
#include <string.h>

typedef uint8_t Uint8;
typedef uint16_t Uint16;
typedef uint32_t Uint32;
typedef Uint32 SDL_AudioDeviceID;
typedef int SDL_SpinLock;
typedef struct SDL_AudioSpec {
    int freq;
    Uint16 format;
    Uint8 channels, silence;
    Uint16 samples, padding;
    Uint32 size;
    void (*callback)(void *, Uint8 *, int);
    void *userdata;
} SDL_AudioSpec;

#define SDL_INIT_AUDIO 0x10u
#define SDL_AUDIO_ALLOW_FREQUENCY_CHANGE 1
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
#define AUDIO_S16SYS 0x9010u
#else
#define AUDIO_S16SYS 0x8010u
#endif
#define SDL_zero(value) memset(&(value), 0, sizeof(value))

int SDL_InitSubSystem(Uint32 flags);
SDL_AudioDeviceID SDL_OpenAudioDevice(const char *device, int input,
    const SDL_AudioSpec *want, SDL_AudioSpec *have, int allowed);
void SDL_CloseAudioDevice(SDL_AudioDeviceID device);
void SDL_PauseAudioDevice(SDL_AudioDeviceID device, int pause);
const char *SDL_GetError(void);
void SDL_AtomicLock(SDL_SpinLock *lock);
void SDL_AtomicUnlock(SDL_SpinLock *lock);
#endif
