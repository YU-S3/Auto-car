#include "line.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { MAX_RUNS = 14, MAX_STEP = 5 };
typedef struct {
    int16_t left, right;
    int8_t prev_row, prev_run;
    float quality, score;
} Run;
typedef struct {
    int y, n;
    Run runs[MAX_RUNS];
} Row;

static int low(int a, int b) {
    return a < b ? a : b;
}
static int high(int a, int b) {
    return a > b ? a : b;
}
static float clip(float a) {
    return fmaxf(0.f, fminf(1.f, a));
}
static float center(const Run *r) {
    return .5f * (r->left + r->right);
}
static float width_of(const Run *r) {
    return (float)(1 + r->right - r->left);
}
const char *line_method_name(LineThreshold m) {
    const char *const names[] = {"fixed", "otsu", "local"};
    return (unsigned)m <= LINE_LOCAL ? names[m] : "unknown";
}
const char *line_polarity_name(LinePolarity p) {
    const char *const names[] = {"auto", "bright", "dark"};
    return (unsigned)p <= LINE_DARK ? names[p] : "unknown";
}
const char *line_status_name(LineStatus s) {
    const char *const names[] = {
        "ok",   "short_gap", "black_frame",    "white_frame", "low_contrast", "no_near_anchor",
        "lost", "ambiguous", "low_confidence", "bad_input",   "side_exit"};
    return (unsigned)s <= LINE_SIDE_EXIT ? names[s] : "unknown";
}

static int percentile(const int hist[256], int rank) {
    int sum = 0;
    for (int i = 0; i < 256; i++) {
        sum += hist[i];
        if (sum > rank)
            return i;
    }
    return 255;
}
static int otsu(const int hist[256], int n) {
    double total = 0, partial = 0, best = -1;
    int num = 0, cut = 0;
    for (int i = 0; i < 256; i++)
        total += i * (double)hist[i];
    for (int i = 0; i < 255; i++) {
        num += hist[i];
        partial += i * (double)hist[i];
        if (!num || num == n)
            continue;
        double d = partial * n - total * num;
        double score = d * d / ((double)num * (n - num));
        if (score > best) {
            best = score;
            cut = i;
        }
    }
    return cut;
}
/* [1 2 1] in both axes. Clamp coordinates at the image border. */
static int smooth(const uint8_t *a, const uint8_t *b, const uint8_t *c, int x, int w) {
    int l = high(0, x - 1), r = low(w - 1, x + 1);
    return (a[l] + 2 * a[x] + a[r] + 2 * (b[l] + 2 * b[x] + b[r]) + c[l] + 2 * c[x] + c[r] + 8) / 16;
}
static void binarize(const uint8_t *im, int w, int h, size_t stride, uint8_t *mask, LineResult *res) {
    int columns[LINE_MAX_W] = {0}, count = 0, radius = res->local_radius;
    int local = res->method == LINE_LOCAL, bright = res->polarity == LINE_BRIGHT;
    if (local)
        for (int y = 0; y <= low(radius, h - 1); y++)
            for (int x = 0; x < w; x++)
                columns[x] += im[y * stride + x];
    for (int y = 0; y < h; y++) {
        const uint8_t *b = im + y * stride, *a = im + high(y - 1, 0) * stride,
                      *c = im + low(y + 1, h - 1) * stride;
        int sum = 0, ny = low(y + radius, h - 1) - high(y - radius, 0) + 1;
        if (local)
            for (int j = 0; j <= low(radius, w - 1); j++)
                sum += columns[j];
        for (int x = 0; x < w; x++) {
            int v = smooth(a, b, c, x, w);
            int fg;
            if (local) {
                int area = ny * (low(x + radius, w - 1) - high(x - radius, 0) + 1);
                int delta = v * area - sum;
                fg = (bright ? delta : -delta) >= res->local_offset * area;
                if (x >= radius)
                    sum -= columns[x - radius];
                if (x + radius + 1 < w)
                    sum += columns[x + radius + 1];
            } else
                fg = bright ? v > res->threshold : v <= res->threshold;
            mask[(size_t)y * w + x] = fg ? 255 : 0;
            count += fg;
        }
        if (local)
            for (int x = 0; x < w; x++) {
                if (y >= radius)
                    columns[x] -= im[(y - radius) * stride + x];
                if (y + radius + 1 < h)
                    columns[x] += im[(y + radius + 1) * stride + x];
            }
    }
    res->foreground_fraction = (float)count / (w * h);
}
static void offer(Row *row, Run candidate) {
    if (row->n < MAX_RUNS) {
        row->runs[row->n++] = candidate;
        return;
    }
    int weakest = 0;
    for (int i = 1; i < row->n; i++)
        if (row->runs[i].quality < row->runs[weakest].quality)
            weakest = i;
    if (candidate.quality > row->runs[weakest].quality)
        row->runs[weakest] = candidate;
}
static void extract(Row *row, const uint8_t *gray, int w, int h, size_t stride, const uint8_t *mask,
                    const LineResult *res) {
    int y = row->y, range = high(1, res->p99 - res->p01);
    const uint8_t *m = mask + (size_t)y * w;
    const uint8_t *b = gray + y * stride, *a = b - stride, *c = b + stride;
    float contrast_floor = fmaxf(2.f, .13f * range);
    int max_width = (int)(w * (.10f + .20f * y / (h - 1)));
    for (int x = 0; x < w;) {
        if (!m[x]) {
            x++;
            continue;
        }
        int l = x++;
        while (x < w && m[x])
            x++;
        int r = x - 1, width = r - l + 1;
        if (width < high(2, w / 120) || width > max_width)
            continue;
        int flank = high(2, low(w / 30, width / 2 + 1));
        if (l < flank + 1 || r + flank + 1 >= w)
            continue;
        int inner = 0, left = 0, right = 0, edge = width / 4;
        for (int i = l + edge; i <= r - edge; i++)
            inner += smooth(a, b, c, i, w);
        for (int i = 1; i <= flank; i++) {
            left += smooth(a, b, c, l - i - 1, w);
            right += smooth(a, b, c, r + i + 1, w);
        }
        float v = (float)inner / (width - 2 * edge), vl = (float)left / flank, vr = (float)right / flank;
        float contrast = res->polarity == LINE_BRIGHT ? v - fmaxf(vl, vr) : fminf(vl, vr) - v;
        if (contrast < contrast_floor)
            continue;
        Run run = {(int16_t)l, (int16_t)r, -1, -1, clip(contrast / (.48f * range + 1.f)), -1e6f};
        offer(row, run);
    }
}
/* A path starts at the bottom and can bridge at most MAX_STEP-1 absent
 * scans. A DP node belongs to one run, never to an average of competing runs. */
static void link_row(Row rows[], int i, int w) {
    Row *row = &rows[i];
    for (int j = 0; j < row->n; j++) {
        Run *cur = &row->runs[j];
        float x = center(cur), cw = width_of(cur);
        float reward = .65f + .55f * cur->quality;
        if (i <= 2 && fabsf(x - .5f * (w - 1)) < .43f * w)
            cur->score = reward - .50f * i - 1.5f * fabsf(x - .5f * (w - 1)) / w;
        for (int k = high(0, i - MAX_STEP); k < i; k++)
            for (int p = 0; p < rows[k].n; p++) {
                Run *prev = &rows[k].runs[p];
                if (prev->score < -100.f)
                    continue;
                float dy = (float)(rows[k].y - row->y), dx = fabsf(x - center(prev)), pw = width_of(prev);
                if (dx > .012f * w + 1.15f * dy || fmaxf(cw, pw) > 2.2f * fminf(cw, pw) + 1)
                    continue;
                float score = prev->score + reward - .40f * (i - k - 1) - .42f * dx / (dy + .012f * w) -
                              .48f * fabsf(cw - pw) / fmaxf(cw, pw);
                if (score > cur->score) {
                    cur->score = score;
                    cur->prev_row = (int8_t)k;
                    cur->prev_run = (int8_t)p;
                }
            }
    }
}
static void invalid_controls(LineResult *res) {
    res->path_valid = 0;
    res->near_pt = res->mid_pt = res->far_pt = (LinePoint){NAN, NAN};
    res->lateral_px = res->lookahead_px = res->heading_deg = res->curvature_per_px = NAN;
}
static float interpolate(const LineResult *r, float y) {
    for (int i = 1; i < r->span_count; i++) {
        LineSpan a = r->spans[i - 1], b = r->spans[i];
        if (y <= a.y && y >= b.y) {
            float t = (a.y - y) / (a.y - b.y);
            return .5f * ((1 - t) * (a.left + a.right) + t * (b.left + b.right));
        }
    }
    return NAN;
}
static LinePoint point(const LineResult *r, int h, float fraction) {
    float y = (h - 1) * fraction, x = interpolate(r, y);
    /* Suppress single-row quantization while keeping the target row fixed. */
    float ya = interpolate(r, y - .012f * h), yb = interpolate(r, y + .012f * h);
    if (isfinite(ya) && isfinite(yb))
        x = .25f * (ya + 2 * x + yb);
    return (LinePoint){x, y};
}
/* Check a thin, connected arm leaving the selected stripe. Looking above and
 * below the arm rejects broad patches of foreground. A corner and a branch
 * both need a route decision when a forward-only centre would hide the exit. */
static int side_arm(const uint8_t *mask, int w, int h, int x, int y, int side) {
    int length = high(8, w / 4), clearance = high(3, h / 14);
    if (x + side * length < 0 || x + side * length >= w)
        return 0;
    for (int slope = -4; slope <= 4; slope++) {
        int last = y + slope * length / 10;
        if (last < clearance || last >= h - clearance || !mask[last * w + x + side * length])
            continue;
        int hits = 0, thin = 0;
        for (int d = 1; d <= length; d++) {
            int row = y + slope * d / 10, col = x + side * d;
            int index = row * w + col;
            if (mask[index]) {
                hits++;
                if (!mask[index - clearance * w] && !mask[index + clearance * w])
                    thin++;
            }
        }
        if (hits * 10 >= length * 9 && thin * 10 >= length * 6)
            return 1;
    }
    return 0;
}

static int find_side_exit(const uint8_t *mask, int w, int h, LineResult *r) {
    int s = 0, margin = high(3, h / 14);
    int top = high(margin, r->spans[r->span_count - 1].y - margin);
    int bottom = low(h - 1 - margin, r->spans[0].y);
    for (int y = bottom; y >= top; y--) {
        while (s + 1 < r->span_count && abs(y - r->spans[s + 1].y) < abs(y - r->spans[s].y))
            s++;
        LineSpan span = r->spans[s];
        int x = (span.left + span.right) / 2;
        if (!mask[y * w + x])
            continue;
        int sides = side_arm(mask, w, h, x, y, -1) | (side_arm(mask, w, h, x, y, 1) << 1);
        if (sides) {
            r->exit_sides = sides;
            r->exit_x = x;
            r->exit_y = y;
            return 1;
        }
    }
    return 0;
}

static void track(const uint8_t *image, int w, int h, size_t stride, const uint8_t *mask, LineResult *r) {
    Row rows[LINE_SCANS] = {0};
    int best_i = -1, best_j = -1;
    float best = -1e5f;
    /* Each scan has a distinct y even on the smallest supported image. */
    int bottom = (int)lroundf(.94f * (h - 1)), top = (int)lroundf(.24f * (h - 1));
    int n = low(LINE_SCANS, bottom - top + 1);
    for (int i = 0; i < n; i++) {
        rows[i].y = bottom - (i * (bottom - top) + (n - 1) / 2) / (n - 1);
        extract(&rows[i], image, w, h, stride, mask, r);
        link_row(rows, i, w);
        for (int j = 0; j < rows[i].n; j++)
            if (rows[i].runs[j].score > best) {
                best = rows[i].runs[j].score;
                best_i = i;
                best_j = j;
            }
    }
    if (best_i < 0) {
        r->status = LINE_NO_ANCHOR;
        return;
    }
    int first = best_i, k = best_i, j = best_j, count = 0;
    LineSpan reversed[LINE_SCANS];
    float quality = 0;
    while (k >= 0) {
        Run u = rows[k].runs[j];
        reversed[count++] = (LineSpan){rows[k].y, u.left, u.right};
        quality += u.quality;
        first = k;
        k = u.prev_row;
        j = u.prev_run;
    }
    for (int i = 0; i < count; i++)
        r->spans[i] = reversed[count - 1 - i];
    r->span_count = count;
    r->missing_scans = best_i - first + 1 - count;
    float coverage = (float)count / n, continuity = (float)count / (best_i - first + 1);
    r->confidence = clip(coverage * (.45f + .55f * quality / count) * continuity);
    if (coverage < .62f || best_i < .78f * (n - 1)) {
        r->status = LINE_LOST;
        return;
    }
    /* Competitors must reach comparable distance and remain spatially distinct. */
    for (int i = high(0, best_i - 2); i <= best_i; i++)
        for (int p = 0; p < rows[i].n; p++) {
            Run *alt = &rows[i].runs[p];
            if (alt->score >= .90f * best &&
                fabsf(center(alt) - center(&rows[best_i].runs[best_j])) > .105f * w) {
                r->status = LINE_AMBIGUOUS;
                r->confidence *= .5f;
                return;
            }
        }
    if (r->confidence < .49f) {
        r->status = LINE_LOW_CONFIDENCE;
        return;
    }
    if (find_side_exit(mask, w, h, r)) {
        r->status = LINE_SIDE_EXIT;
        return;
    }
    LinePoint a = point(r, h, .86f), b = point(r, h, .61f), c = point(r, h, .37f);
    if (!isfinite(a.x) || !isfinite(b.x) || !isfinite(c.x)) {
        r->status = LINE_LOST;
        return;
    }
    float dx1 = b.x - a.x, dy1 = a.y - b.y, dx2 = c.x - b.x, dy2 = b.y - c.y;
    r->near_pt = a;
    r->mid_pt = b;
    r->far_pt = c;
    r->lateral_px = a.x - .5f * (w - 1);
    r->lookahead_px = c.x - .5f * (w - 1);
    r->heading_deg = atan2f(c.x - a.x, a.y - c.y) * 57.2957795f;
    r->curvature_per_px =
        2 * (dy1 * dx2 - dx1 * dy2) / (hypotf(dx1, dy1) * hypotf(dx2, dy2) * hypotf(c.x - a.x, a.y - c.y));
    r->path_valid = 1;
    r->status = r->missing_scans ? LINE_SHORT_GAP : LINE_OK;
}
static LineResult evaluate(const uint8_t *im, int w, int h, size_t stride, uint8_t *mask, LineResult base,
                           LinePolarity polarity) {
    base.polarity = polarity;
    binarize(im, w, h, stride, mask, &base);
    if (base.image_valid)
        track(im, w, h, stride, mask, &base);
    return base;
}
int line_process(const uint8_t *im, int w, int h, size_t stride, const LineConfig *cfg, uint64_t id,
                 uint64_t ts, uint8_t *mask, LineResult *out) {
    if (!out)
        return 0;
    *out = (LineResult){.frame_id = id, .timestamp_ms = ts, .status = LINE_BAD_INPUT};
    invalid_controls(out);
    if (!im || !cfg || !mask || w < 32 || w > LINE_MAX_W || h < 32 || h > LINE_MAX_H ||
        stride < (size_t)w || stride > (SIZE_MAX - (size_t)w) / (size_t)h ||
        (unsigned)cfg->method > LINE_LOCAL || (unsigned)cfg->polarity > LINE_DARK)
        return 0;
    LineResult base = {0};
    int hist[256] = {0};
    int n = w * h;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            hist[im[y * stride + x]]++;
    base.frame_id = id;
    base.timestamp_ms = ts;
    base.method = cfg->method;
    invalid_controls(&base);
    base.gray_min = percentile(hist, 0);
    base.gray_max = percentile(hist, n - 1);
    base.p01 = percentile(hist, n / 100);
    base.p99 = percentile(hist, n - 1 - n / 100);
    base.image_valid = base.p99 - base.p01 >= 4;
    base.status = base.gray_max == 0 ? LINE_BLACK : base.gray_min == 255 ? LINE_WHITE : LINE_LOW_CONTRAST;
    base.local_radius = high(4, w / 13);
    base.local_offset = high(2, (base.p99 - base.p01 + 15) / 16);
    base.threshold = cfg->method == LINE_FIXED ? cfg->fixed : cfg->method == LINE_OTSU ? otsu(hist, n) : -1;
    LinePolarity initial = cfg->polarity == LINE_DARK ? LINE_DARK : LINE_BRIGHT;
    *out = evaluate(im, w, h, stride, mask, base, initial);
    if (cfg->polarity == LINE_AUTO && base.image_valid) {
        LineResult other = evaluate(im, w, h, stride, mask, base, LINE_DARK);
        if (other.status == LINE_SIDE_EXIT || out->status == LINE_SIDE_EXIT) {
            if (other.status == LINE_SIDE_EXIT &&
                (out->status != LINE_SIDE_EXIT || other.confidence > out->confidence))
                *out = other;
            else
                binarize(im, w, h, stride, mask, out);
            return 1;
        }
        int tie = out->path_valid && other.path_valid && fabsf(other.confidence - out->confidence) < .12f;
        /* The gap between two bright lines can itself look like a dark stripe.
         * Preserve the ambiguity seen in one polarity instead of steering into the gap. */
        int opposite_gap = (out->status == LINE_AMBIGUOUS && other.path_valid) ||
                           (other.status == LINE_AMBIGUOUS && out->path_valid);
        int choose_dark =
            other.path_valid && !opposite_gap && (!out->path_valid || other.confidence > out->confidence);
        if (!other.path_valid && !out->path_valid && out->status != LINE_AMBIGUOUS)
            choose_dark = other.status == LINE_AMBIGUOUS || other.confidence > out->confidence;
        if (choose_dark)
            *out = other;
        else
            binarize(im, w, h, stride, mask, out);
        if (tie || opposite_gap) {
            invalid_controls(out);
            out->status = LINE_AMBIGUOUS;
            out->confidence = fminf(.48f, out->confidence);
        }
    }
    return 1;
}
