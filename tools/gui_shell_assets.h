#ifndef DCT3_GUI_SHELL_ASSETS_H
#define DCT3_GUI_SHELL_ASSETS_H

// Packaged launchers may start with any working directory. Look beside the
// executable first (installed assets), then in the checkout (developer builds).
static unsigned char *shell_load_pixels(const char *path, int *w, int *h) {
    char *base = SDL_GetBasePath();
    unsigned char *pixels = NULL;
    if (base) {
        size_t size = strlen(base) + strlen("../") + strlen(path) + 1;
        char *file = SDL_malloc(size);
        if (file) {
            SDL_snprintf(file, size, "%s%s", base, path);
            pixels = stbi_load(file, w, h, NULL, 4);
            if (!pixels) {
                SDL_snprintf(file, size, "%s../%s", base, path);
                pixels = stbi_load(file, w, h, NULL, 4);
            }
            SDL_free(file);
        }
        SDL_free(base);
    }
    return pixels ? pixels : stbi_load(path, w, h, NULL, 4);
}

#endif
