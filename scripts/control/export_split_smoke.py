"""Render the saved Rerun views and stitch a simulation-time-aligned sample."""
import argparse
from bisect import bisect_left, bisect_right
import csv
from io import BytesIO
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time

from PIL import Image, ImageOps
import rerun_cli
from rerun.experimental import ViewerClient

WIDTH, HEIGHT, FPS = 960, 1080, 30
PANE = (WIDTH,HEIGHT//2)
ENCODE = ["-c:v","libx264","-preset","fast","-crf","18","-pix_fmt","yuv420p","-movflags","+faststart"]


def probe(path):
    result = subprocess.check_output(["ffprobe","-v","error","-select_streams","v:0","-show_entries",
        "stream=width,height,r_frame_rate,nb_frames,duration","-of","json",str(path)])
    return json.loads(result)["streams"][0]


def ready_view(proc, port, log):
    client = None
    deadline = time.monotonic()+25.
    while time.monotonic()<deadline and proc.poll() is None:
        try:
            if client is None:
                client = ViewerClient.connect(f"rerun+http://127.0.0.1:{port}/proxy")
            state = client.get_state()
            recording = next((r for r in state.recordings if r.store_id==state.active_recording),None)
            if (not state.loading and recording and any(t.name=="sim_time" for t in recording.timelines)
                    and {v.name for v in state.views}=={"Front camera + wheel paths","3D view"}):
                return client,state
        except ConnectionError:
            pass
        time.sleep(.1)
    raise RuntimeError(f"Rerun did not open both saved views: {log}")


def screenshot(client, view):
    image = Image.open(BytesIO(client.take_screenshot(view))).convert("RGB")
    return ImageOps.pad(image,PANE,method=Image.Resampling.LANCZOS,color="#15171b")


def follow_track(output):
    samples = []
    for file,x,y in (("trace.jsonl","x","y"),("birds-trace.jsonl","x","y"),
                     ("headland-trace.jsonl","east","north")):
        with (output/file).open() as trace:
            for line in trace:
                row = json.loads(line)
                samples.append((row["time"],row[x],row[y]))
    samples.sort()
    times = [row[0] for row in samples]
    def sample(t):
        i = bisect_right(times,t)
        if i==0:
            return samples[0][1:]
        if i==len(samples):
            return samples[-1][1:]
        a,b = samples[i-1],samples[i]
        u = (t-a[0])/(b[0]-a[0])
        return (a[1]+u*(b[1]-a[1]),a[2]+u*(b[2]-a[2]))
    return sample


def capture_rerun(output, times, rate, full=False):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1",0))
        port = listener.getsockname()[1]
    binary = Path(rerun_cli.__file__).with_name("rerun")
    log = output/"rerun-export.log"
    with tempfile.TemporaryFile() as data, log.open("wb") as logs, tempfile.TemporaryDirectory() as settings:
        subprocess.run([str(binary),"rrd","filter","--drop-entity","/world/camera/color/status",
            str(output/"rerun.rrd")],stdout=data,stderr=logs,check=True)
        data.seek(0)
        env = dict(os.environ,XDG_DATA_HOME=settings,XDG_CONFIG_HOME=settings)
        for key in ("DISPLAY","WAYLAND_DISPLAY"):
            env.pop(key,None)
        with subprocess.Popen([str(binary),"--headless","--bind","127.0.0.1","--port",str(port),"--renderer","vulkan",
            "--window-size","960x1220","-"],stdin=data,stdout=logs,stderr=logs,env=env) as proc:
            try:
                client,state = ready_view(proc,port,log)
                blueprint = client.get_blueprint("recording").blueprint
                for archetypes in blueprint.values():
                    layout = archetypes.get("ContainerBlueprint")
                    if layout and layout.get("container_kind")=="Vertical":
                        layout["row_shares"] = [1.,1.]
                view_paths = {v.name:f"/view/{v.view_id}" for v in state.views}
                x,y,z = json.loads((output/"setup.json").read_text())["start"]
                eye_path = view_paths["3D view"]+"/EyeControls3D"
                def aim(east,north):
                    blueprint[eye_path] = {
                        "EyeControls3D":{"position":[east-3.,north-18.,z+14.],
                            "look_target":[east+6.,north,z-1.],"eye_up":[0.,0.,1.]},
                    }
                    client.set_blueprint(blueprint,"recording")
                track = follow_track(output) if full else None
                aim(x,y)
                views = {v.name:v.view_id for v in client.get_state().views}
                with subprocess.Popen(["ffmpeg","-v","error","-y","-f","rawvideo","-pix_fmt","rgb24",
                    "-s",f"{WIDTH}x{HEIGHT}","-framerate",str(rate),"-i","-",*ENCODE,str(output/"rerun.mp4")],
                    stdin=subprocess.PIPE) as encoder:
                    try:
                        for i,stamp in enumerate(times):
                            if i and i%(30*rate)==0:
                                print(f"Rerun export: {i/rate:.0f}/{len(times)/rate:.0f}s",flush=True)
                            if track is not None:
                                east,north = track(stamp)
                                if (east-x)**2+(north-y)**2 > .22**2:
                                    x,y = east,north
                                    aim(x,y)
                            client.set_time("sim_time",duration=stamp,play_state="paused")
                            frame = Image.new("RGB",(WIDTH,HEIGHT))
                            frame.paste(screenshot(client,views["3D view"]),(0,0))
                            frame.paste(screenshot(client,views["Front camera + wheel paths"]),(0,PANE[1]))
                            if i in (0,len(times)-1):
                                state = client.get_state()
                                active = next(r for r in state.recordings if r.store_id==state.active_recording)
                                if abs(active.current_time-round(stamp*1e9)) > 2:
                                    raise RuntimeError("Rerun did not seek to the native frame timestamp")
                            encoder.stdin.write(frame.tobytes())
                    finally:
                        encoder.stdin.close()
                    if encoder.wait(timeout=20):
                        raise RuntimeError("could not encode the Rerun panel")
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()


def export(output):
    capture = json.loads((output/"capture.json").read_text())
    with (output/"gearbox-native.sim-time.csv").open() as f:
        rows = [(int(index),float(stamp)) for index,stamp in csv.reader(f)]
    native = probe(output/"gearbox-native.mp4")
    rate_num,rate_den = (int(s) for s in native["r_frame_rate"].split("/"))
    if (rate_den!=1 or rate_num not in (12,15,60) or int(native["nb_frames"])!=len(rows)
            or any(index!=i for i,(index,_) in enumerate(rows,1))):
        raise RuntimeError("native MP4 does not have a one-to-one frame/timestamp mapping")
    stamps = [stamp for _,stamp in rows]
    spans = []
    step = max(1,rate_num//FPS)
    rate = rate_num//step
    if "shots" in capture:
        for start,stop in capture["shots"]:
            a = bisect_left(stamps,max(start,capture["camera_start"]))
            b = bisect_right(stamps,min(stop,capture["camera_end"]))
            if b-a < rate_num:
                raise RuntimeError(f"shot has less than a second of common data: {start:.2f}–{stop:.2f}")
            spans.append((a,b))
    else:
        first = bisect_left(stamps,max(capture["move_at"]+.45,capture["camera_start"]))
        count = min(90,(bisect_right(stamps,capture["camera_end"])-first)//step)
        if count < 60:
            raise RuntimeError("less than two seconds of shared native and Rerun data")
        spans.append((first,first+step*count))
    for first,end in spans:
        if any(abs(stamps[i]-stamps[i-1]-1/rate_num)>.00001 for i in range(first+1,end)):
            raise RuntimeError(f"selected native footage did not step at {rate_num} simulated frames per second")
    selected = [stamps[i] for a,b in spans for i in range(a,b,step)]
    count = len(selected)
    print(f"Rendering {count} paired frames on sim_time {selected[0]:.3f}–{selected[-1]:.3f}s",flush=True)
    full = capture.get("full_sequence",False)
    capture_rerun(output,selected,rate,full)
    outputs = "".join(f"[v{i}]" for i in range(len(spans)))
    cut = [f"[0:v]split={len(spans)}"+outputs] if len(spans)>1 else []
    segments = []
    for i,(a,b) in enumerate(spans):
        source = f"[v{i}]" if len(spans)>1 else "[0:v]"
        segments.append(f"[s{i}]")
        cut.append(source+f"trim=start_frame={a}:end_frame={b},select=not(mod(n\\,{step})),"
                   f"setpts=N/({rate}*TB),setsar=1"+segments[-1])
    if len(spans)>1:
        cut.append("".join(segments)+f"concat=n={len(spans)}:v=1:a=0[out]")
    else:
        cut[-1] = cut[-1].replace("[s0]","[out]")
    subprocess.run(["ffmpeg","-v","error","-y","-i",str(output/"gearbox-native.mp4"),
        "-filter_complex_threads","2","-filter_complex",";".join(cut),
        "-map","[out]","-r",str(rate),*ENCODE,str(output/"gearbox.mp4")],check=True)
    movie = "full-nest-and-flock" if full else ("nest-and-flock" if "shots" in capture else "split-test")
    movie_rate = 24 if full else FPS
    composite = f"[0:v][1:v]hstack=inputs=2:shortest=1,fps={movie_rate}"
    if "shots" in capture:
        composite += f",fade=t=in:d=0.3,fade=t=out:st={count/rate-.45:.3f}:d=0.45"
    subprocess.run(["ffmpeg","-v","error","-y","-i",str(output/"gearbox.mp4"),"-i",str(output/"rerun.mp4"),
        "-filter_complex_threads","2","-filter_complex",composite,*ENCODE,str(output/f"{movie}.mp4")],check=True)
    reports = {}
    for name,w in (("gearbox",WIDTH),("rerun",WIDTH),(movie,WIDTH*2)):
        stream = probe(output/f"{name}.mp4")
        out_rate = movie_rate if name==movie else rate
        frames = count*out_rate//rate
        if (stream["width"],stream["height"],stream["r_frame_rate"],int(stream["nb_frames"]))!=(w,HEIGHT,f"{out_rate}/1",frames):
            raise RuntimeError(f"wrong dimensions, rate or frame count in {name}.mp4: {stream}")
        reports[name] = stream
    (output/"export.json").write_text(json.dumps(dict(sim_time=selected,streams=reports),indent=2)+"\n")
    print(f"Video: {output/f'{movie}.mp4'}",flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    export(parser.parse_args().output.resolve())
