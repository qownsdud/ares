"""Isaac 뷰포트 렌더를 바로 mp4 로 저장한다 (화면 캡처가 아니라서 화면이 잠겨 있어도, 창이 없어도 된다).

    attach(simulation_app)      SimulationApp 을 만든 직후 한 번
켜고 끄기: 환경변수 ARES_REC_CTL 파일에 출력 경로(.mp4)를 쓰면 시작, 파일을 지우면 끝.
시각은 벽시계 기준이라 웹 녹화와 나란히 붙일 수 있다. 시작 시각은 <출력>.start 에 적는다.
원본 스크립트에 붙이기:  python.sh viewport_recorder.py <원본.py> [원본 인자...]   (원본은 고치지 않는다)
"""
import ctypes, os, queue, subprocess, sys, threading, time

CTL = os.path.expanduser(os.environ.get("ARES_REC_CTL", "/tmp/ares_rec_ctl")); FPS = float(os.environ.get("ARES_REC_FPS", "12"))


class Recorder:
    def __init__(self):
        self.out = None; self.q = None; self.next_t = 0.0; self.busy = False; self.check_t = 0.0
        ctypes.pythonapi.PyCapsule_GetPointer.restype = ctypes.c_void_p
        ctypes.pythonapi.PyCapsule_GetPointer.argtypes = [ctypes.py_object, ctypes.c_char_p]

    def tick(self, _e=None):
        t = time.time()
        if t - self.check_t > 0.5:
            self.check_t = t; want = open(CTL).read().strip() if os.path.exists(CTL) else None
            if want != self.out: self.stop(); self.out = want or None; self.q = queue.Queue(8) if want else None
        if not self.out or self.busy or t < self.next_t: return
        self.next_t = t + 1.0 / FPS - 0.005
        from omni.kit.viewport.utility import capture_viewport_to_buffer, get_active_viewport
        self.busy = True; capture_viewport_to_buffer(get_active_viewport(), self.on_frame)

    def on_frame(self, cap, size, w, h, fmt):
        self.busy = False
        if self.q is None: return
        data = ctypes.string_at(ctypes.pythonapi.PyCapsule_GetPointer(cap, None), size)
        if not getattr(self.q, "started", False):
            self.q.started = True; threading.Thread(target=self.writer, args=(self.q, self.out, w, h), daemon=True).start()
        try: self.q.put_nowait(data)
        except queue.Full: pass

    @staticmethod
    def writer(q, out, w, h):
        os.makedirs(os.path.dirname(out), exist_ok=True); open(out + ".start", "w").write(str(time.time()))
        p = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-use_wallclock_as_timestamps", "1", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{w}x{h}", "-i", "-",
                              "-vf", "scale=1280:-2,format=yuv420p", "-fps_mode", "vfr", "-c:v", "h264_nvenc", "-cq", "25", "-movflags", "+frag_keyframe+empty_moov", out], stdin=subprocess.PIPE)
        while (d := q.get()) is not None: p.stdin.write(d)
        p.stdin.close(); p.wait(); print(f"[REC] 저장 {out}", flush=True)

    def stop(self):
        if self.q is not None: self.q.put(None); self.q = None


def attach(_app):
    import omni.kit.app
    r = Recorder(); r.sub = omni.kit.app.get_app().get_post_update_event_stream().create_subscription_to_pop(r.tick); print(f"[REC] 준비: {CTL}", flush=True)
    return r


if __name__ == "__main__":
    import runpy
    import isaacsim
    sys.argv = sys.argv[1:]; Base = isaacsim.SimulationApp; keep = []

    def make(*a, **k):
        app = Base(*a, **k); keep.append(attach(app)); return app
    isaacsim.SimulationApp = make; sys.path.insert(0, os.path.dirname(os.path.abspath(sys.argv[0]))); runpy.run_path(sys.argv[0], run_name="__main__")
