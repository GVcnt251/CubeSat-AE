#include "target_detect.h"
#include <string.h>
#include <math.h>


typedef struct {
    int x0, y0, x1, y1;
    int area;
    int overflow;
    uint32_t sum_i;     /* soma das intensidades do blob */
} blob_t;

static inline int  mget(const cc_det_ws_t *ws, int i) { return (ws->mask[i >> 5] >> (i & 31)) & 1u; }
static inline void mclr(cc_det_ws_t *ws, int i)       { ws->mask[i >> 5] &= ~(1u << (i & 31)); }

void cc_det_cfg_default(cc_det_cfg_t *c)
{
    c->dark_ratio   = 0.30f;
    c->min_area     = 40;
    c->max_area     = 6000;
    c->min_fill     = 0.60f;
    c->max_fill     = 0.95f;
    c->max_aspect   = 1.6f;
    c->min_contrast = 20.0f;
    c->min_rel_contrast = 0.50f;
    c->min_bg       = 60;
}

static void flood(cc_det_ws_t *ws, const uint8_t *img, int seed, int max_area, int width, int height, blob_t *b)
{
    int sp = 0;
    b->x0 = width; b->y0 = height; b->x1 = -1; b->y1 = -1;
    b->area = 0; b->overflow = 0; b->sum_i = 0;

    mclr(ws, seed);
    ws->stack[sp++] = (uint32_t)seed;

    while (sp > 0) {
        int idx = (int)ws->stack[--sp];
        int y = idx / width, x = idx - y * width;

        b->area++;
        b->sum_i += img[idx];
        if (x < b->x0) b->x0 = x;
        if (x > b->x1) b->x1 = x;
        if (y < b->y0) b->y0 = y;
        if (y > b->y1) b->y1 = y;
        if (b->area > max_area) b->overflow = 1;

        int nb[4] = { x > 0 ? idx - 1 : -1, x < width - 1 ? idx + 1 : -1,
                      y > 0 ? idx - width : -1, y < height - 1 ? idx + width : -1 };
        for (int k = 0; k < 4; k++) {
            int n = nb[k];
            if (n < 0 || !mget(ws, n)) continue;
            if (sp >= CC_DET_STACK) { b->overflow = 2; return; }  /* componente incompleto */
            mclr(ws, n);
            ws->stack[sp++] = (uint32_t)n;
        }
    }
}

static int ring_stats(const uint8_t *img, const blob_t *b, int off, float thr, float *mean, int *n_dark, int width, int height)
{
    int x0 = b->x0 - off, x1 = b->x1 + off, y0 = b->y0 - off, y1 = b->y1 + off;
    long sum = 0; int n = 0, nd = 0;
#define SAMPLE(xx, yy) do { if ((xx) >= 0 && (xx) < width && (yy) >= 0 && (yy) < height) { \
        int v = img[(yy) * width + (xx)]; sum += v; n++; if (v < thr) nd++; } } while (0)
    for (int x = x0; x <= x1; x++) { SAMPLE(x, y0); SAMPLE(x, y1); }
    for (int y = y0 + 1; y < y1; y++) { SAMPLE(x0, y); SAMPLE(x1, y); }
#undef SAMPLE
    *mean = n ? (float)sum / (float)n : 0.0f;
    *n_dark = nd;
    return n;
}

static void detect(const cc_det_cfg_t *cfg, cc_det_ws_t *ws, const uint8_t *img,
                   int width, int height, int scale, cc_det_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!cfg || !ws || !img || !isfinite(cfg->dark_ratio) ||
        cfg->dark_ratio <= 0.0f || cfg->dark_ratio >= 1.0f ||
        cfg->min_area <= 0 || cfg->max_area < cfg->min_area || cfg->max_area > CC_IMG_N)
        return;

    const int pixels = width * height;
    const int area_scale = scale * scale;
    const int min_area = (cfg->min_area + area_scale - 1) / area_scale;
    const int max_area = cfg->max_area / area_scale;

    /* 1) histograma (subamostrado 2x2); adapta se houver ecrã brilhante numa sala escura */
    uint32_t hist[256];
    memset(hist, 0, sizeof(hist));
    uint32_t total = 0;
    for (int y = 0; y < height; y += 2) {
        const uint8_t *row = img + y * width;
        for (int x = 0; x < width; x += 2) { hist[row[x]]++; total++; }
    }
    uint32_t acc = 0, target90 = total - total / 10, target97 = total - total / 33;
    int bg90 = 255, bg97 = 255;
    for (int v = 0; v < 256; v++) {
        acc += hist[v];
        if (bg90 == 255 && acc >= target90) bg90 = v;
        if (bg97 == 255 && acc >= target97) { bg97 = v; break; }
    }
    int bg = bg90;
    if (bg97 >= cfg->min_bg && bg97 > bg90 + 40 && (int)(0.85f * bg97) > bg)
        bg = (int)(0.85f * bg97);
    out->bg = (float)bg;
    if (bg < cfg->min_bg) return;             /* câmara tapada / cena escura */
    float thr = (float)bg * cfg->dark_ratio;
    out->threshold = thr;

    /* 2) máscara de pixels escuros */
    memset(ws->mask, 0, ((pixels + 31) / 32) * sizeof(ws->mask[0]));
    int ithr = (int)thr;
    for (int i = 0; i < pixels; i++)
        if (img[i] < ithr) ws->mask[i >> 5] |= 1u << (i & 31);

    /* 3) componentes ligados -> melhor candidato */
    float best_score = -1.0f; blob_t bb = {0}; float bb_ring = 0, bb_in = 0;
    int cand = 0;

    for (int wi = 0; wi < (pixels + 31) / 32; wi++) {
        uint32_t m;
        while ((m = ws->mask[wi]) != 0) {
            int seed = wi * 32 + __builtin_ctz(m);

            blob_t b;
            flood(ws, img, seed, max_area, width, height, &b);
            /* Incomplete components cannot be safely classified: reject this frame. */
            if (b.overflow == 2) return;

            if (b.overflow || b.area > max_area) {
                continue;
            }
            if (b.area < min_area) continue;
            cand++;

            int bw = b.x1 - b.x0 + 1, bh = b.y1 - b.y0 + 1;
            if (b.x0 == 0 || b.y0 == 0 || b.x1 == width - 1 || b.y1 == height - 1) continue;
            float aspect = bw > bh ? (float)bw / bh : (float)bh / bw;
            float fill = (float)b.area / (float)(bw * bh);
            if (aspect > cfg->max_aspect || fill < cfg->min_fill || fill > cfg->max_fill) continue;

            float ring; int nd;
            int ns = ring_stats(img, &b, 4 / scale, thr, &ring, &nd, width, height);
            if (ns < 8 || nd * 10 > ns) continue;
            float inner = (float)b.sum_i / (float)b.area;
            float contrast = ring - inner;
            if (contrast < cfg->min_contrast || contrast < cfg->min_rel_contrast * ring) continue;

            float fill_delta = fill - 0.785f;
            if (fill_delta < 0.0f) fill_delta = -fill_delta;
            float circ = 1.0f - 2.0f * fill_delta;
            float score = contrast * (circ > 0.1f ? circ : 0.1f);
            if (score > best_score) { best_score = score; bb = b; bb_ring = ring; bb_in = inner; }
        }
    }
    out->n_cand = (uint8_t)(cand > 255 ? 255 : cand);
    if (best_score < 0.0f) return;

    /* 4) centroide sub-pixel */
    float mid = 0.5f * (bb_ring + bb_in);
    float sw = 0, sx = 0, sy = 0;
    int ex = 2 / scale;
    for (int y = bb.y0 - ex; y <= bb.y1 + ex; y++) {
        if (y < 0 || y >= height) continue;
        for (int x = bb.x0 - ex; x <= bb.x1 + ex; x++) {
            if (x < 0 || x >= width) continue;
            float w = mid - (float)img[y * width + x];
            if (w > 0) { sw += w; sx += w * (float)(x - bb.x0); sy += w * (float)(y - bb.y0); }
        }
    }
    if (sw <= 0) return;
    out->found    = 1;
    out->x        = scale * ((float)bb.x0 + sx / sw) + 0.5f * (scale - 1);
    out->y        = scale * ((float)bb.y0 + sy / sw) + 0.5f * (scale - 1);
    out->area     = bb.area * area_scale;
    out->fill     = (float)bb.area / (float)((bb.x1 - bb.x0 + 1) * (bb.y1 - bb.y0 + 1));
    out->contrast = bb_ring - bb_in;
}


void cc_detect(const cc_det_cfg_t *cfg, cc_det_ws_t *ws, const uint8_t *img, cc_det_t *out)
{
    detect(cfg, ws, img, CC_IMG_W, CC_IMG_H, 1, out);
}

void cc_detect_half(const cc_det_cfg_t *cfg, cc_det_ws_t *ws, const uint8_t *img, cc_det_t *out)
{
    detect(cfg, ws, img, CC_IMG_W / 2, CC_IMG_H / 2, 2, out);
}
