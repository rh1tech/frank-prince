/*
 * frank-prince — the machine under SDLPoP: what its seg009.c and lighting.c
 * did with SDL2's 24-bit surfaces, on the 8-bit ones of prince_pic.h, and
 * the picture's way to prince_video.c. The functions keep the engine's names
 * and do the same to the pixels (tools/host_compare.sh checks that against
 * SDLPoP on SDL2).
 *
 * SDLPoP: Copyright (C) 2013-2025 Dávid Nagy
 * Changes: Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "common.h"

#include "prince_video.h"

static inline uint32_t rgb6(rgb_type c) {
	return (uint32_t)(uint8_t)(c.r << 2) << 16 | (uint32_t)(uint8_t)(c.g << 2) << 8 | (uint8_t)(c.b << 2);
}
extern rgb_type palette[256];

/* ---- files: the card's /prince is where the engine runs (prince_files.c) ---- */

bool file_exists(const char *filename) { return access(filename, F_OK) == 0; }

const char *find_first_file_match(char *dst, int size, char *format, const char *filename) {
	snprintf(dst, (size_t)size, format, ".", filename);
	return dst;
}
const char *locate_save_file_(const char *filename, char *dst, int size) {
	snprintf(dst, (size_t)size, "%s", filename);
	return dst;
}
const char *locate_file_(const char *filename, char *path_buffer, int buffer_size) {
	(void)path_buffer, (void)buffer_size;
	return filename;
}

/* ---- the end ---- */

void quit(int exit_code) { prince_quit(exit_code ? "The game stopped: see the message it showed." : NULL); }
void restore_stuff(void) {}

/* ---- images ---- */

image_type *decode_image(image_data_type *image_data, dat_pal_type *pal) {
	const int height = image_data->height, width = image_data->width, flags = image_data->flags;
	if (height == 0) return NULL;
	const int depth = ((flags >> 12) & 7) + 1, cmeth = (flags >> 8) & 0x0F, stride = calc_stride(image_data);
	byte *packed = pic_need(calloc((size_t)height, (size_t)stride));
	decompr_img(packed, image_data, stride * height, cmeth, stride);
	const int ncolors = depth > 4 ? 256 : 16;
	image_type *image = pic_image(width, height, ncolors);
	byte *d = image->pixels;
	const int mask = (1 << depth) - 1;
	for (int y = 0; y < height; ++y) {
		const byte *s = packed + y * stride;
		for (int x = 0, sh = 8 - depth; x < width; ++x) {
			*d++ = (byte)(*s >> sh & mask);
			if ((sh -= depth) < 0) sh = 8 - depth, ++s;
		}
	}
	free(packed);
	/* 0 stays black, for the blitters that draw it (hit points, the shadow) */
	SDL_Color *c = image->format->palette->colors;
	for (int i = 1; i < 16; ++i)
		c[i] = (SDL_Color){(Uint8)(pal->vga[i].r << 2), (Uint8)(pal->vga[i].g << 2), (Uint8)(pal->vga[i].b << 2), 255};
	return image;
}

image_type *load_image(int resource_id, dat_pal_type *pal) {
	data_location where;
	int size;
	void *data = load_from_opendats_alloc(resource_id, "png", &where, &size);
	if (where == data_none || !data) return NULL;
	image_type *image = where == data_DAT ? decode_image(data, pal) : pic_png(data, (size_t)size);
	if (!image && where != data_DAT) printf("load_image: res%d.png is no PNG this can read\n", resource_id);
	free(data);
	return image;
}

void set_chtab_palette(chtab_type *chtab, byte *colors, int n_colors) {
	if (!chtab) return;
	SDL_Color c[256];
	if (n_colors > 256) n_colors = 256;
	for (int i = 0; i < n_colors; ++i, colors += 3)
		c[i] = (SDL_Color){(Uint8)(colors[0] << 2), (Uint8)(colors[1] << 2), (Uint8)(colors[2] << 2), 255};
	/* colour 0 is the background's (level 8's other colours in 1.3) */
	c[0] = (SDL_Color){0, 0, 0, 0};
	for (int i = 0; i < chtab->n_images; ++i) {
		if (!chtab->images[i]) continue;
		SDL_Palette *p = chtab->images[i]->format->palette;
		SDL_SetPaletteColors(p, c, 0, MIN(n_colors, p->ncolors));
	}
}

/* ---- screens ---- */

surface_type *make_offscreen_buffer(const rect_type *rect) { return pic_screen(rect->right, rect->bottom); }

peel_type *read_peel_from_screen(const rect_type *rect) {
	peel_type *result = pic_need(calloc(1, sizeof(peel_type)));
	result->rect = *rect;
	result->peel = pic_screen(MAX(rect->right - rect->left, 0), MAX(rect->bottom - rect->top, 0));
	const SDL_Rect r = {rect->left, rect->top, result->peel->w, result->peel->h};
	pic_blit(current_target_surface, &r, result->peel, 0, 0, PIC_OPAQUE, 0);
	return result;
}

void method_1_blit_rect(surface_type *target, surface_type *source, const rect_type *target_rect,
                        const rect_type *source_rect, int blit) {
	SDL_Rect r;
	rect_to_sdlrect(source_rect, &r);
	pic_blit(source, &r, target, target_rect->left, target_rect->top,
	         blit == blitters_0_no_transp ? PIC_OPAQUE : PIC_KEYED, 0);
}

image_type *method_3_blit_mono(image_type *image, int xpos, int ypos, int blitter, byte color) {
	(void)blitter;
	pic_blit(image, NULL, current_target_surface, xpos, ypos, PIC_MONO, pic_color(rgb6(palette[color])));
	return image;
}

const rect_type *method_5_rect(const rect_type *rect, int blit, byte color) {
	(void)blit;
	SDL_Rect r;
	rect_to_sdlrect(rect, &r);
	pic_fill_rect(current_target_surface, &r, pic_color(rgb6(palette[color])));
	return rect;
}

void draw_rect_with_alpha(const rect_type *rect, byte color, byte alpha) {   /* black, half: the timers' */
	(void)color, (void)alpha;
	SDL_Rect r;
	rect_to_sdlrect(rect, &r);
	pic_dim_rect(current_target_surface, &r);
}

image_type *method_6_blit_img_to_scr(image_type *image, int xpos, int ypos, int blit) {
	if (image == NULL) {
		printf("method_6_blit_img_to_scr: image == NULL\n");
		return NULL;
	}
	int mode = PIC_KEYED;
	uint32_t arg = 0;
	if (blit == blitters_9_black) mode = PIC_MONO;
	else if (blit == blitters_0_no_transp) mode = PIC_OPAQUE;
	else if (blit == blitters_3_xor) mode = PIC_XOR;
	else if (blit >= blitters_colored_flame && blit <= blitters_colored_flame_last) {
		const int color = blit - blitters_colored_flame;
		mode = PIC_TORCH;
		arg = (uint32_t)((color >> 4 & 3) * 85) << 16 | (uint32_t)((color >> 2 & 3) * 85) << 8 | (uint32_t)((color & 3) * 85);
	}
	pic_blit(image, NULL, current_target_surface, xpos, ypos, mode, arg);
	return image;
}

/* a flash: the picture's black in another colour */
void set_bg_attr(int vga_pal_index, int hc_pal_index) {
	if (!enable_flash || vga_pal_index != 0) return;
	const SDL_Rect r = {0, 0, offscreen_surface->w, offscreen_surface->h};
	pic_fill_rect(onscreen_surface_, &r, pic_color(rgb6(palette[hc_pal_index])));
	if (upside_down) flip_screen(offscreen_surface);
	pic_blit(offscreen_surface, NULL, onscreen_surface_, 0, 0, PIC_KEYED, 0);
	if (hc_pal_index == 0) update_lighting(&rect_top);
	if (upside_down) flip_screen(offscreen_surface);
}

/* ---- the torches' light: SDLPoP multiplied by a smooth mask; here in eight
 * steps, dithered, each with its table of colours ---- */

#define LIGHT_W 320
#define LIGHT_H 192
#define LIGHT_STEPS 8
static byte *light;                              /* 128: far from a torch .. 255 */
static byte (*light_lut)[256];
static uint32_t light_lut_made;

void init_lighting(void) {
	if (!enable_lighting || lighting_mask) return;
	FILE *fp = fopen("data/light.png", "rb");
	if (fp) {
		byte *file = pic_need(malloc(65536));
		const size_t n = fread(file, 1, 65536, fp);
		fclose(fp);
		lighting_mask = pic_png(file, n);
		free(file);
	}
	if (!lighting_mask) {
		printf("no light.png: no torch light\n");
		enable_lighting = 0;
		return;
	}
	light = pic_need(malloc(LIGHT_W * LIGHT_H));
	light_lut = pic_need(malloc(LIGHT_STEPS * 256));
}

void redraw_lighting(void) {
	if (!enable_lighting || !lighting_mask || !curr_room_tiles || is_cutscene) return;
	memset(light, 128, LIGHT_W * LIGHT_H);
	const SDL_Color *c = lighting_mask->format->palette->colors;
	const int w = lighting_mask->w, h = lighting_mask->h;
	for (int tile_pos = 0; tile_pos < 30; tile_pos++) {
		const int tile_type = curr_room_tiles[tile_pos] & 0x1F;
		if (tile_type != tiles_19_torch && tile_type != tiles_30_torch_with_debris) continue;
		const int x0 = (tile_pos % 10) * 32 + 48 - w / 2, y0 = (tile_pos / 10) * 63 + 22 - h / 2;
		const byte *p = lighting_mask->pixels;
		for (int y = y0; y < y0 + h; y++)
			for (int x = x0; x < x0 + w; x++, p++) {
				if (x < 0 || y < 0 || x >= LIGHT_W || y >= LIGHT_H) continue;
				byte *d = &light[(upside_down ? LIGHT_H - 1 - y : y) * LIGHT_W + x];
				const int v = *d + (*p ? c[*p].r : 0);
				*d = (byte)(v > 255 ? 255 : v);
			}
	}
}

void update_lighting(const rect_type *rect) {
	if (!enable_lighting || !lighting_mask || !curr_room_tiles || is_cutscene) return;
	static const byte bayer[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
	const int x0 = MAX(rect->left, 0), x1 = MIN(rect->right, LIGHT_W), y0 = MAX(rect->top, 0), y1 = MIN(rect->bottom, LIGHT_H);
	for (int y = y0; y < y1; y++) {
		byte *d = (byte *)onscreen_surface_->pixels + y * onscreen_surface_->pitch;
		const byte *l = light + y * LIGHT_W;
		for (int x = x0; x < x1; x++) {
			if (!d[x]) continue;
			/* 128..255 to step 0..7, the light between two of them dithered */
			const int step = MIN(((l[x] - 128) * 7 * 16 / 127 + bayer[y & 3][x & 3]) >> 4, LIGHT_STEPS - 1);
			if (step == LIGHT_STEPS - 1) continue;
			if (light_lut_made != pic_generation) {
				memset(light_lut, 0, LIGHT_STEPS * 256);
				light_lut_made = pic_generation;
			}
			byte *e = &light_lut[step][d[x]];
			if (!*e) {
				const uint32_t c = pic_rgb[d[x]], m = 128 + (uint32_t)step * 127 / 7;
				*e = pic_color_near(((c >> 16 & 255) * m / 255) << 16 | ((c >> 8 & 255) * m / 255) << 8 | (c & 255) * m / 255);
			}
			d[x] = *e;
		}
	}
}

/* ---- the picture out ---- */

void set_gr_mode(byte grmode) {
	(void)grmode;
	onscreen_surface_ = pic_screen(GAME_W, GAME_H);
	graphics_mode = gmMcgaVga;
	load_font();
}

int set_joy_mode(void) {   /* either is taken as it is used (prince_input.c) */
	is_joyst_mode = 0;
	is_keyboard_mode = 1;
	return 0;
}

SDL_Surface *get_final_surface(void) { return onscreen_surface_; }

static void timer_box(rect_type *box, const char *text, int color) {
	const int chars = MAX((int)strlen(text) - 8, 0) + 6;
	box->left = 0;
	box->right = (short)(7 + chars * 9);
	const rect_type at = {(short)(box->top + 2), 2, (short)(box->top + 10), 100};
	draw_rect_with_alpha(box, color_0_black, 128);
	show_text_with_color(&at, halign_left, valign_top, text, color);
}

/* the cheats' timers, on the screen only while it is copied out */
static int overlay_rows(void) {
	char text[32];
	rect_type box = {0, 0, 11, 0};
	if (is_timer_displayed && start_level > 0) {
		if (rem_min < 0) snprintf(text, sizeof text, "%02d:%02d:%02d", -(rem_min + 1), (719 - rem_tick) / 12, (719 - rem_tick) % 12);
		else snprintf(text, sizeof text, "%02d:%02d:%02d", rem_min - 1, rem_tick / 12, rem_tick % 12);
		timer_box(&box, text, textstate.textcolor);
		if (!replaying) return 11;
		snprintf(text, sizeof text, "T: %d", (int)curr_tick);
		box.top += 12, box.bottom += 12;
		timer_box(&box, text, textstate.textcolor);
		return 23;
	}
	if (fixes->fix_quicksave_during_feather && is_feather_timer_displayed && start_level > 0 && is_feather_fall > 0) {
		const int tps = (int)get_ticks_per_sec(timer_1);
		snprintf(text, sizeof text, "%02d:%02d", is_feather_fall / tps, is_feather_fall % tps);
		timer_box(&box, text, color_10_brightgreen);
		return 11;
	}
	return 0;
}

void update_screen(void) {
	static byte kept[GAME_W * 24];
	const bool overlay = start_level > 0 && (is_timer_displayed || is_feather_timer_displayed);
	int rows = 0;
	if (overlay) {
		surface_type *was = current_target_surface;
		memcpy(kept, onscreen_surface_->pixels, sizeof kept);
		current_target_surface = onscreen_surface_;
		rows = overlay_rows();
		current_target_surface = was;
	}
	static int fade_out = -1;
	if (pic_rgb_dirty || pic_fade != fade_out) {
		pic_rgb_dirty = false;
		fade_out = pic_fade;
		video_palette(pic_rgb, pic_fade);
	}
	video_present(onscreen_surface_->pixels);
	if (rows) memcpy(onscreen_surface_->pixels, kept, (size_t)(rows * GAME_W));
	pic_frame();
}

/* ---- replays' options: memory as a stream ---- */

SDL_RWops *SDL_RWFromMem(void *mem, int size) {
	SDL_RWops *rw = pic_need(malloc(sizeof *rw));
	*rw = (SDL_RWops){mem, 0, (size_t)size};
	return rw;
}
size_t SDL_RWwrite(SDL_RWops *rw, const void *p, size_t size, size_t n) {
	if (rw->at + size * n > rw->size) return 0;
	memcpy(rw->base + rw->at, p, size * n);
	rw->at += size * n;
	return n;
}
size_t SDL_RWread(SDL_RWops *rw, void *p, size_t size, size_t n) {
	if (rw->at + size * n > rw->size) return 0;
	memcpy(p, rw->base + rw->at, size * n);
	rw->at += size * n;
	return n;
}
Sint64 SDL_RWtell(SDL_RWops *rw) { return (Sint64)rw->at; }
int SDL_RWclose(SDL_RWops *rw) {
	free(rw);
	return 0;
}
