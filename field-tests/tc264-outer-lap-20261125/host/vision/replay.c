#include <windows.h>
#include <shlobj.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <wchar.h>
#include "line.h"
#include "imaging.h"

enum { PATH_CAP = 32768 };
typedef struct {
    int w, h;
    uint8_t *bgr;
} Canvas;
static int make_path(wchar_t *dst, const wchar_t *dir, const char *file) {
    return swprintf(dst, PATH_CAP, L"%ls/%hs", dir, file) > 0;
}
static void dot(Canvas im, int x, int y, unsigned rgb) {
    if (x < 0 || x >= im.w || y < 0 || y >= im.h)
        return;
    uint8_t *p = im.bgr + 3 * ((size_t)y * im.w + x);
    p[0] = (uint8_t)rgb;
    p[1] = (uint8_t)(rgb >> 8);
    p[2] = (uint8_t)(rgb >> 16);
}
static void segment(Canvas im, int x, int y, int u, int v, unsigned color) {
    int dx = abs(u - x), sx = x < u ? 1 : -1, dy = -abs(v - y), sy = y < v ? 1 : -1, e = dx + dy;
    for (;;) {
        dot(im, x, y, color);
        if (x == u && y == v)
            break;
        int e2 = 2 * e;
        if (e2 >= dy) {
            e += dy;
            x += sx;
        }
        if (e2 <= dx) {
            e += dx;
            y += sy;
        }
    }
}
static int stretch(int v, int a, int b) {
    if (b <= a)
        return v;
    int s = 255 * (v - a) / (b - a);
    return s < 0 ? 0 : s > 255 ? 255 : s;
}
static void overlay(Canvas im, const uint8_t *gray, const uint8_t *mask, const LineResult *r) {
    for (int i = 0; i < im.w * im.h; i++) {
        int g = stretch(gray[i], r->p01, r->p99) * 3 / 4;
        uint8_t *p = im.bgr + 3 * i;
        p[0] = (uint8_t)g;
        p[1] = (uint8_t)g;
        p[2] = (uint8_t)g;
        if (mask[i]) {
            p[0] = (uint8_t)(g + 32);
            p[2] = (uint8_t)(g + 22);
        }
    }
    for (int y = 0; y < im.h; y += 4)
        dot(im, (im.w - 1) / 2, y, 0xaaaaaa);
    for (int i = 0; i < r->span_count; i++) {
        LineSpan s = r->spans[i];
        int x = (s.left + s.right) / 2;
        unsigned edge = r->path_valid ? 0x62ff63 : 0xb6a0a0;
        dot(im, s.left, s.y, edge);
        dot(im, s.right, s.y, edge);
        if (!r->path_valid)
            continue;
        dot(im, x, s.y, 0x00edff);
        if (i) {
            LineSpan p = r->spans[i - 1];
            segment(im, (p.left + p.right) / 2, p.y, x, s.y, 0x00edff);
            if (p.y - s.y <= (int)ceilf(.70f * (im.h - 1) / (LINE_SCANS - 1))) {
                segment(im, p.left, p.y, s.left, s.y, edge);
                segment(im, p.right, p.y, s.right, s.y, edge);
            }
        }
    }
    if (r->exit_sides) {
        int x = r->exit_x, y = r->exit_y;
        int left = (r->exit_sides & 1) ? x - im.w / 9 : x;
        int right = (r->exit_sides & 2) ? x + im.w / 9 : x;
        segment(im, left, y, right, y, 0xff7817);
        segment(im, x, y - 4, x, y + 4, 0xff7817);
    }
    if (r->path_valid) {
        LinePoint points[] = {r->near_pt, r->mid_pt, r->far_pt};
        for (int i = 0; i < 3; i++) {
            int x = (int)lroundf(points[i].x), y = (int)lroundf(points[i].y);
            unsigned col = i == 2 ? 0xffaf12 : 0xffffff;
            segment(im, x - 3, y, x + 3, y, col);
            segment(im, x, y - 3, x, y + 3, col);
        }
    }
}
static void number(FILE *f, float v) {
    if (isfinite(v))
        fprintf(f, "%.7g", (double)v);
    else
        fputs("null", f);
}
static void json_point(FILE *f, LinePoint p) {
    if (isfinite(p.x))
        fprintf(f, "[%.4f,%.4f]", (double)p.x, (double)p.y);
    else
        fputs("null", f);
}
static void emit_json(FILE *f, const LineResult *r, double ms) {
    fprintf(f,
            "{\"method\":\"%s\",\"polarity\":\"%s\",\"image_valid\":%s,\"path_valid\":%s,"
            "\"status\":\"%s\",\"confidence\":%.5f,\"elapsed_ms\":%.6f,\"threshold\":",
            line_method_name(r->method), line_polarity_name(r->polarity), r->image_valid ? "true" : "false",
            r->path_valid ? "true" : "false", line_status_name(r->status), (double)r->confidence, ms);
    if (r->threshold < 0)
        fputs("null", f);
    else
        fprintf(f, "%d", r->threshold);
    fprintf(
        f,
        ",\"local_radius\":%d,\"local_offset\":%d,\"gray_min\":%d,\"gray_max\":%d,\"p01\":%d,\"p99\":%d,"
        "\"foreground_fraction\":%.5f,\"measured_scans\":%d,\"missing_scans\":%d,\"near\":",
        r->local_radius, r->local_offset, r->gray_min, r->gray_max, r->p01, r->p99,
        (double)r->foreground_fraction, r->span_count, r->missing_scans);
    json_point(f, r->near_pt);
    fputs(",\"mid\":", f);
    json_point(f, r->mid_pt);
    fputs(",\"far\":", f);
    json_point(f, r->far_pt);
    fputs(",\"lateral_px\":", f);
    number(f, r->lateral_px);
    fputs(",\"lookahead_px\":", f);
    number(f, r->lookahead_px);
    fputs(",\"heading_deg\":", f);
    number(f, r->heading_deg);
    fputs(",\"curvature_per_px\":", f);
    number(f, r->curvature_per_px);
    fputs(",\"spans_y_left_right\":[", f);
    for (int i = 0; i < r->span_count; i++) {
        LineSpan s = r->spans[i];
        fprintf(f, "%s[%d,%d,%d]", i ? "," : "", s.y, s.left, s.right);
    }
    fputs("],\"side_exit\":", f);
    if (r->exit_sides)
        fprintf(f, "{\"x\":%d,\"y\":%d,\"left\":%s,\"right\":%s}", r->exit_x, r->exit_y,
                (r->exit_sides & 1) ? "true" : "false", (r->exit_sides & 2) ? "true" : "false");
    else
        fputs("null", f);
    fputs("}", f);
}
static int run(const wchar_t *input, const wchar_t *dir, int selection, LineConfig config, uint64_t id,
               uint64_t ts, int supplied) {
    uint8_t *gray = NULL, *mask = NULL, *preview = NULL, *rgb = NULL;
    FILE *json = NULL, *html = NULL;
    wchar_t path[PATH_CAP];
    int w, h, ok = 0;
    if (!load_gray(input, &gray, &w, &h)) {
        fwprintf(stderr, L"Cannot decode image (32..752 x 32..480): %ls\n", input);
        return 0;
    }
    wchar_t full[PATH_CAP];
    DWORD length = GetFullPathNameW(dir, PATH_CAP, full, NULL);
    if (!length || length >= PATH_CAP)
        goto done;
    int made = SHCreateDirectoryExW(NULL, full, NULL);
    if (made != ERROR_SUCCESS && made != ERROR_ALREADY_EXISTS && made != ERROR_FILE_EXISTS)
        goto done;
    size_t n = (size_t)w * h;
    mask = malloc(n);
    rgb = malloc(3 * n);
    preview = malloc(n);
    if (!mask || !rgb || !preview)
        goto done;
    if (!make_path(path, full, "gray.png") || !save_png(path, gray, w, h, 1))
        goto done;
    if (!make_path(path, full, "result.json") || !(json = _wfopen(path, L"wb")))
        goto done;
    if (!make_path(path, full, "index.html") || !(html = _wfopen(path, L"wb")))
        goto done;
    fprintf(json,
            "{\"frame_id\":%" PRIu64 ",\"timestamp_ms\":%" PRIu64 ",\"timestamp_source\":\"%s\","
            "\"requested_polarity\":\"%s\",\"width\":%d,\"height\":%d,\"methods\":[\n",
            id, ts, supplied ? "supplied" : "pc_replay_utc", line_polarity_name(config.polarity), w, h);
    fprintf(html,
            "<!doctype html><html lang='zh-CN'><meta charset='UTF-8'><title>循线回放</title>"
            "<style>body{font:16px system-ui;max-width:980px;margin:2em auto;padding:0 "
            "1em}img{width:min(42vw,410px);image-rendering:pixelated}"
            "figure{display:inline-block;margin:0 .5em 0 0}p{line-height:1.6}</style><h1>循线回放</h1>"
            "<p>帧 %" PRIu64 " · %d × %d · 时间戳 %" PRIu64 " ms（%s）</p>"
            "<figure><img src='gray.png'><figcaption>原始灰度</figcaption></figure>"
            "<figure><img src='contrast.png'><figcaption>百分位拉伸，仅供观察</figcaption></figure>"
            "<p>"
            "淡紫为前景，绿色点为选中条带的左右边界，青线为中心。白十字为近、中目标，黄十字为远处前瞻。无效"
            "帧仅用灰点标记候选边界。</p>",
            id, w, h, ts, supplied ? "输入提供" : "PC 回放 UTC");
    LARGE_INTEGER freq, start, end;
    QueryPerformanceFrequency(&freq);
    int emitted = 0;
    for (int mode = 0; mode < 3; mode++) {
        if (selection >= 0 && selection != mode)
            continue;
        config.method = (LineThreshold)mode;
        LineResult r;
        QueryPerformanceCounter(&start);
        if (!line_process(gray, w, h, w, &config, id, ts, mask, &r))
            goto done;
        QueryPerformanceCounter(&end);
        double ms = 1000. * (end.QuadPart - start.QuadPart) / freq.QuadPart;
        if (!emitted) {
            for (size_t i = 0; i < n; i++)
                preview[i] = (uint8_t)stretch(gray[i], r.p01, r.p99);
            if (!make_path(path, full, "contrast.png") || !save_png(path, preview, w, h, 1))
                goto done;
        }
        const char *name = line_method_name(r.method);
        char file[64];
        snprintf(file, sizeof(file), "%s-binary.png", name);
        if (!make_path(path, full, file) || !save_png(path, mask, w, h, 1))
            goto done;
        overlay((Canvas){w, h, rgb}, gray, mask, &r);
        snprintf(file, sizeof(file), "%s-overlay.png", name);
        if (!make_path(path, full, file) || !save_png(path, rgb, w, h, 3))
            goto done;
        if (emitted++)
            fputs(",\n", json);
        emit_json(json, &r, ms);
        fprintf(html,
                "<h2>%s</h2><figure><img src='%s-binary.png'><figcaption>二值图</figcaption></figure>"
                "<figure><img src='%s-overlay.png'><figcaption>路径检测</figcaption></figure>"
                "<p>%s · %s · 置信度 %.2f · 耗时 %.3f ms · 前景 %.1f%%",
                name, name, name, line_status_name(r.status), line_polarity_name(r.polarity),
                (double)r.confidence, ms, 100. * r.foreground_fraction);
        if (r.path_valid)
            fprintf(html,
                    "<br>近 / 中 / 远中心 x = %.1f / %.1f / %.1f px，横向偏差 %+.1f px，前瞻横向偏差 %+.1f "
                    "px，方向 %+.1f°，曲率 %+.5f px⁻¹",
                    r.near_pt.x, r.mid_pt.x, r.far_pt.x, r.lateral_px, r.lookahead_px, r.heading_deg,
                    r.curvature_per_px);
        else if (r.exit_sides)
            fputs(" · 橙色标出横向出口，等待选路", html);
        else
            fputs(" · 控制参考无效", html);
        fputs("</p>", html);
        printf("%s: %s, %s, confidence %.3f, %.3f ms", name, line_status_name(r.status),
               line_polarity_name(r.polarity), r.confidence, ms);
        if (r.path_valid)
            printf(", lateral %+.2f px, heading %+.2f deg", r.lateral_px, r.heading_deg);
        putchar('\n');
    }
    fputs("\n]}\n", json);
    fputs("<p><a href='result.json'>完整数值与扫描行</a></p></html>", html);
    ok = !ferror(json) && !ferror(html);
done:
    if (json && fclose(json))
        ok = 0;
    if (html && fclose(html))
        ok = 0;
    free(rgb);
    free(preview);
    free(mask);
    free(gray);
    if (!ok)
        fwprintf(stderr, L"Replay failed; check output directory %ls\n", dir);
    return ok;
}
static int uint_arg(const wchar_t *s, uint64_t *v) {
    if (!*s || *s < L'0' || *s > L'9')
        return 0;
    errno = 0;
    wchar_t *end;
    *v = wcstoull(s, &end, 10);
    return !errno && !*end;
}
int wmain(int argc, wchar_t **argv) {
    int selection = -1, supplied = 0;
    LineConfig cfg = {LINE_OTSU, LINE_AUTO, 15};
    uint64_t id = 0, ts = 0;
    if (argc < 3 || (argc - 3) % 2)
        goto usage;
    for (int i = 3; i < argc; i += 2) {
        const wchar_t *key = argv[i], *v = argv[i + 1];
        uint64_t u;
        if (!wcscmp(key, L"--fixed") && uint_arg(v, &u) && u <= 255)
            cfg.fixed = (uint8_t)u;
        else if (!wcscmp(key, L"--frame-id") && uint_arg(v, &id)) {
        } else if (!wcscmp(key, L"--timestamp-ms") && uint_arg(v, &ts))
            supplied = 1;
        else if (!wcscmp(key, L"--method")) {
            if (!wcscmp(v, L"all"))
                selection = -1;
            else if (!wcscmp(v, L"fixed"))
                selection = LINE_FIXED;
            else if (!wcscmp(v, L"otsu"))
                selection = LINE_OTSU;
            else if (!wcscmp(v, L"local"))
                selection = LINE_LOCAL;
            else
                goto usage;
        } else if (!wcscmp(key, L"--polarity")) {
            if (!wcscmp(v, L"bright"))
                cfg.polarity = LINE_BRIGHT;
            else if (!wcscmp(v, L"dark"))
                cfg.polarity = LINE_DARK;
            else if (!wcscmp(v, L"auto"))
                cfg.polarity = LINE_AUTO;
            else
                goto usage;
        } else
            goto usage;
    }
    if (!supplied) {
        FILETIME ft;
        ULARGE_INTEGER t;
        GetSystemTimeAsFileTime(&ft);
        t.LowPart = ft.dwLowDateTime;
        t.HighPart = ft.dwHighDateTime;
        ts = t.QuadPart / 10000ULL - 11644473600000ULL;
    }
    if (!imaging_open()) {
        fputs("Windows Imaging Component unavailable\n", stderr);
        return 1;
    }
    int ok = run(argv[1], argv[2], selection, cfg, id, ts, supplied);
    imaging_close();
    return ok ? 0 : 1;
usage:
    fputs("vision-replay INPUT.png OUTPUT_DIR [--method all|fixed|otsu|local] [--fixed 0..255] "
          "[--polarity auto|bright|dark] [--frame-id N] [--timestamp-ms UNIX_MS]\n",
          stderr);
    return 2;
}
