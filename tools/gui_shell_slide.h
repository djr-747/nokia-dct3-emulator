// SDL input for a movable handset cover. Positions use the same design grid as the key caps.
#ifndef GUI_SHELL_SLIDE_H
#define GUI_SHELL_SLIDE_H

typedef struct { int16_t x, y, w; } ShellSpan;
typedef struct {
    const char *image;
    int travel;
    const ShellSpan *spans;
    int span_count;
    const KeyId *covered;
    int covered_count;
} ShellSlideDef;

typedef struct {
    const ShellSlideDef *def;
    SDL_Texture *texture;
    int scale_percent;
    int open, drag, start_y, moved, offset;
} GuiShellSlide;

static int lcd_render_height(const ModelProfile *prof, int width, int fallback) {
    if (!prof || !prof->lcd.width || prof->lcd.pixel_aspect <= 0) return fallback;
    return (int)(width * prof->lcd.height / (prof->lcd.width * prof->lcd.pixel_aspect) + 0.5f);
}

static int slide_travel(const GuiShellSlide *s) {
    return (s->def->travel * s->scale_percent + 50) / 100;
}

static int slide_covers_key(const GuiShellSlide *s, KeyId key) {
    if (!s->def || s->open) return 0;
    for (int i = 0; i < s->def->covered_count; i++)
        if (key == s->def->covered[i]) return 1;
    return 0;
}

// Sample the texture at destination pixel centres. An edge at e includes the
// first destination pixel whose centre lies on or beyond the scaled edge.
static int shell_mask_edge(int e, int scale) { return (e * scale + 49) / 100; }

static SDL_Rect shell_mask_rect(SDL_Rect r, int scale) {
    int x = shell_mask_edge(r.x, scale), y = shell_mask_edge(r.y, scale);
    return (SDL_Rect){x, y, shell_mask_edge(r.x + r.w, scale) - x,
                            shell_mask_edge(r.y + r.h, scale) - y};
}

static SDL_Rect shell_mask_span(ShellSpan s, int scale) {
    return shell_mask_rect((SDL_Rect){s.x, s.y, s.w, 1}, scale);
}

static int shell_spans_contain(const ShellSpan *spans, int count, int scale, int x, int y) {
    SDL_Point p = {x, y};
    for (int i = 0; i < count; i++) {
        SDL_Rect r = shell_mask_span(spans[i], scale);
        if (SDL_PointInRect(&p, &r)) return 1;
    }
    return 0;
}

static void slide_move(GuiShellSlide *s, int y) {
    int travel = slide_travel(s), delta = y - s->start_y;
    if (SDL_abs(delta) >= 4) s->moved = 1;
    s->offset = SDL_clamp((s->open ? travel : 0) + delta, 0, travel);
}

static void slide_settle(GuiShellSlide *s, int open) {
    s->open = open;
    s->drag = 0;
    s->offset = open ? slide_travel(s) : 0;
}

static int slide_event(GuiShellSlide *s, const SDL_Event *e) {
    if (!s->def) return 0;
    switch (e->type) {
    case SDL_KEYDOWN:
        if (!e->key.repeat && e->key.keysym.sym == SDLK_F6) {
            slide_settle(s, !s->open);
            return 1;
        }
        break;
    case SDL_MOUSEBUTTONDOWN:
        if (e->button.button == SDL_BUTTON_LEFT &&
            shell_spans_contain(s->def->spans, s->def->span_count, s->scale_percent,
                                e->button.x, e->button.y - s->offset)) {
            s->drag = 1;
            s->moved = 0;
            s->start_y = e->button.y;
            return 1;
        }
        break;
    case SDL_MOUSEMOTION:
        if (s->drag) { slide_move(s,e->motion.y); return 1; }
        break;
    case SDL_MOUSEBUTTONUP:
        if (e->button.button == SDL_BUTTON_LEFT && s->drag) {
            slide_move(s,e->button.y);
            slide_settle(s, s->moved ? s->offset * 2 >= slide_travel(s) : !s->open);
            return 1;
        }
        break;
    case SDL_WINDOWEVENT:
        if (s->drag && (e->window.event == SDL_WINDOWEVENT_FOCUS_LOST ||
                        e->window.event == SDL_WINDOWEVENT_LEAVE ||
                        e->window.event == SDL_WINDOWEVENT_HIDDEN ||
                        e->window.event == SDL_WINDOWEVENT_MINIMIZED))
            slide_settle(s,s->open);
        break;
    }
    return 0;
}

static void slide_draw(const GuiShellSlide *s, SDL_Renderer *ren, SDL_Rect body) {
    if (s->texture) {
        body.y += s->offset;
        SDL_RenderCopy(ren,s->texture,NULL,&body);
    }
}
#endif
