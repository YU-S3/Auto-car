"""Observe primary-field row selections in a separate build of MyGo's C scanner.

The replay feeds the byte-identical primary fields to this probe *after* the
timed closed loop. Hooks record accepted rows, never the column carried over
an empty row. If another source layout is used, leave this overlay unavailable.
"""
import base64
import struct
import subprocess


def compile_probe(tmp, tree):
    control = tree / "control"
    if (control / "vision" / "vision.c").is_file():
        control = control / "vision"
    source = (control / "vision.c").read_text(encoding="utf-8")
    guided = "RouteView route_view_guided(" in source
    hooks = [
        ("v.threshold=t;", "v.threshold=t; memcpy(cuts,thresh,sizeof cuts);", 1),
        ("centre[y]=x;", "rows[y]=(unsigned char)(best+1); centre[y]=x;", 1),
        ("long long w=rw[k];", "obs_inliers[yk]=(unsigned char)(rx[k]+1); long long w=rw[k];", 2 if guided else 1),
        ("v.near_x=fit_nx;v.far_x=fit_fx;", "fit_used=1; v.near_x=fit_nx;v.far_x=fit_fx;", 2),
    ]
    if guided:
        # Discard the preliminary anchor inliers when the full fit is selected.
        hooks.append(("int min_inlier_y=HEIGHT", "memset(obs_inliers,0,sizeof obs_inliers); int min_inlier_y=HEIGHT", 1))
    for old, new, count in hooks:
        if source.count(old) != count:
            return None
        source = source.replace(old, new)
    program = tmp / "probe.c"
    program.write_text("""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
static unsigned char rows[120], obs_inliers[120];
static int cuts[3], fit_used;
""" + source + """
int main(void) {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    Pixel im[WIDTH*HEIGHT];
    size_t n;
    int far_only;
    while ((far_only=fgetc(stdin)) != EOF) {
        if ((n=fread(im,1,sizeof im,stdin)) != sizeof im) return 2;
        memset(rows,0,sizeof rows);
        memset(obs_inliers,0,sizeof obs_inliers);
        fit_used=0;
        RouteView v=""" + ("route_view_guided(im,far_only,0)" if guided else "route_view(im)") + """;
        int32_t info[]={cuts[0],cuts[1],cuts[2],v.valid,v.near_x,v.far_x,fit_used};
        if(fwrite(info,sizeof info,1,stdout)!=1 || fwrite(rows,sizeof rows,1,stdout)!=1 ||
           fwrite(obs_inliers,sizeof obs_inliers,1,stdout)!=1) return 2;
    }
    return ferror(stdin) || fflush(stdout) ? 2 : 0;
}
""", encoding="utf-8")
    exe = tmp / "vision-probe.exe"
    subprocess.run(["gcc", "-std=c11", "-O2", "-I", control, program, "-lm", "-o", exe], check=True)
    return exe


def measure_rows(exe, images, us, modes):
    record = struct.Struct("<7i120s120s")
    inputs = b"".join(bytes([modes[seq]]) + image for seq, image in images.items())
    output = subprocess.run([exe], input=inputs, capture_output=True, check=True).stdout
    if len(output) != len(images) * record.size:
        raise ValueError("Missing primary-field observations")
    frames = {}
    for seq, (*meta, rows, fit) in zip(images, record.iter_unpack(output)):
        frames[seq] = dict(cuts=meta[:3], primary=meta[3:6], us=us.get(seq),
                           rows=base64.b64encode(rows).decode("ascii"))
        if meta[6]:
            frames[seq]["fit"] = base64.b64encode(fit).decode("ascii")
    return frames
