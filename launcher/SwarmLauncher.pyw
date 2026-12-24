import os
import queue
import subprocess
import threading
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

S = "~/swarm_ws/scripts"
VENV = "source ~/venv-ardupilot/bin/activate"
NOWIN = getattr(subprocess, "CREATE_NO_WINDOW", 0)
MODE_COURSE = "Obstacle course (Gazebo + RViz)"
MODE_MP = "Mission Planner leader-follower"
MODE_SHOW = "Light show (RViz only)"
MODE_SLAM = "Single drone SLAM (lidar + RViz)"
MODE_SMAP = "Swarm mapping (lidar + RViz)"
FORMS = ("wedge", "line", "column", "ring", "grid", "stack")
RVIZ_CMD = ("LIBGL_ALWAYS_SOFTWARE=1 nohup bash -c 'source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash "
            "&& rviz2 -d ~/swarm_ws/scripts/swarm.rviz' > ~/swarm_ws/logs/rviz.log 2>&1 &")


class App:
    def __init__(self, root):
        self.root = root
        self.q = queue.Queue()
        self.session = None
        self.tail = None
        self.course_only = []
        root.title("Drone Swarm Launcher")
        root.geometry("880x720")

        setup = ttk.LabelFrame(root, text="Setup", padding=8)
        setup.pack(fill="x", padx=8, pady=(8, 4))
        ttk.Label(setup, text="Mode").grid(row=0, column=0, sticky="w")
        self.mode = tk.StringVar(value=MODE_COURSE)
        cb = ttk.Combobox(setup, textvariable=self.mode, values=(MODE_COURSE, MODE_SLAM, MODE_SMAP, MODE_MP, MODE_SHOW),
                          state="readonly", width=34)
        cb.grid(row=0, column=1, padx=6)
        cb.bind("<<ComboboxSelected>>", lambda e: self.apply_mode())
        ttk.Label(setup, text="Drones").grid(row=0, column=2, padx=(12, 0))
        self.n = tk.StringVar(value="3")
        ttk.Spinbox(setup, from_=1, to=200, width=4, textvariable=self.n).grid(row=0, column=3, padx=6)
        ttk.Button(setup, text="Launch / restart", command=self.launch).grid(row=0, column=4, padx=(14, 4))
        ttk.Button(setup, text="Stop all", command=self.stop).grid(row=0, column=5, padx=4)

        ttk.Label(setup, text="Scenario").grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.scenario = tk.StringVar(value="forest")
        sc = ttk.Combobox(setup, textvariable=self.scenario, values=("forest", "city", "mixed"),
                          state="readonly", width=12)
        sc.grid(row=1, column=1, sticky="w", padx=6, pady=(6, 0))
        ttk.Label(setup, text="Seed").grid(row=1, column=2, padx=(12, 0), pady=(6, 0))
        self.seed = tk.StringVar(value="7")
        sd = ttk.Spinbox(setup, from_=1, to=999, width=5, textvariable=self.seed)
        sd.grid(row=1, column=3, padx=6, pady=(6, 0))
        rv = ttk.Button(setup, text="Reopen RViz", command=self.rviz)
        rv.grid(row=1, column=4, padx=(14, 4), pady=(6, 0))
        self.course_only += [sc, sd, rv]
        ttk.Button(setup, text="Check setup", command=lambda: self.run(
            "~/swarm_ws/scripts/doctor.sh", "check the setup")).grid(
            row=5, column=0, sticky="w", pady=(6, 0))
        self.openstudio = tk.BooleanVar(value=True)
        ttk.Checkbutton(setup, text="Open the show studio after launch", variable=self.openstudio).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Button(setup, text="Open show studio", command=self.open_studio).grid(
            row=4, column=4, columnspan=2, padx=(14, 4), pady=(6, 0))
        self.showgz = tk.BooleanVar(value=True)
        ttk.Checkbutton(setup, text="Open the Gazebo window after launch", variable=self.showgz).grid(
            row=2, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Button(setup, text="Open Gazebo window", command=self.gz_open).grid(
            row=2, column=4, padx=(14, 4), pady=(6, 0))
        ttk.Button(setup, text="Close Gazebo window", command=self.gz_close).grid(
            row=2, column=5, padx=4, pady=(6, 0))

        fly = ttk.LabelFrame(root, text="Flight", padding=8)
        fly.pack(fill="x", padx=8, pady=4)
        ttk.Button(fly, text="Takeoff", command=self.takeoff).pack(side="left", padx=3)
        go = ttk.Button(fly, text="Go to goal", command=lambda: self.ctl("go"))
        go.pack(side="left", padx=3)
        hold = ttk.Button(fly, text="Hold", command=lambda: self.ctl("hold"))
        hold.pack(side="left", padx=3)
        ttk.Button(fly, text="Land", command=self.land).pack(side="left", padx=3)
        ttk.Button(fly, text="Status", command=self.status).pack(side="left", padx=3)
        ttk.Label(fly, text="Altitude (m)").pack(side="left", padx=(18, 2))
        self.alt = tk.StringVar(value="15")
        ae = ttk.Entry(fly, textvariable=self.alt, width=5)
        ae.pack(side="left")
        ab = ttk.Button(fly, text="Set", width=5, command=self.set_alt)
        ab.pack(side="left", padx=3)
        ttk.Label(fly, text="Spacing (m)").pack(side="left", padx=(14, 2))
        self.spacing = tk.StringVar(value="6")
        pe = ttk.Entry(fly, textvariable=self.spacing, width=5)
        pe.pack(side="left")
        pb = ttk.Button(fly, text="Set", width=5, command=self.set_spacing)
        pb.pack(side="left", padx=3)
        self.course_only += [go, hold, ae, ab, pe, pb]

        fm = ttk.LabelFrame(root, text="Formation (change any time while flying)", padding=8)
        fm.pack(fill="x", padx=8, pady=4)
        for name in FORMS:
            b = ttk.Button(fm, text=name.capitalize(), command=lambda f=name: self.formation(f))
            b.pack(side="left", padx=3)
            self.course_only.append(b)
        self.form_lbl = ttk.Label(fm, text="current: wedge")
        self.form_lbl.pack(side="left", padx=14)
        ttk.Label(fm, text="Speed (m/s)").pack(side="left", padx=(10, 2))
        self.speed = tk.StringVar(value="3")
        se = ttk.Entry(fm, textvariable=self.speed, width=4)
        se.pack(side="left")
        sb = ttk.Button(fm, text="Set", width=5, command=self.set_speed)
        sb.pack(side="left", padx=3)
        self.course_only += [se, sb]

        gl = ttk.LabelFrame(root, text="End point (course area: x -120 to 120, y 30 to 270)", padding=8)
        gl.pack(fill="x", padx=8, pady=4)
        ttk.Label(gl, text="X").pack(side="left")
        self.gx = tk.StringVar(value="0")
        gxe = ttk.Entry(gl, textvariable=self.gx, width=8)
        gxe.pack(side="left", padx=(2, 10))
        ttk.Label(gl, text="Y").pack(side="left")
        self.gy = tk.StringVar(value="240")
        gye = ttk.Entry(gl, textvariable=self.gy, width=8)
        gye.pack(side="left", padx=(2, 10))
        gb = ttk.Button(gl, text="Fly to this point", command=self.goal)
        gb.pack(side="left", padx=3)
        gd = ttk.Button(gl, text="Course goal (0, 240)", command=self.goal_default)
        gd.pack(side="left", padx=3)
        ttk.Label(gl, text="or use 2D Goal Pose in RViz").pack(side="left", padx=12)
        gxe.bind("<Return>", lambda e: self.goal())
        gye.bind("<Return>", lambda e: self.goal())
        self.course_only += [gxe, gye, gb, gd]

        ig = ttk.LabelFrame(root, text="Individual goals (uses the X and Y above)", padding=8)
        ig.pack(fill="x", padx=8, pady=4)
        ttk.Label(ig, text="Drone").pack(side="left")
        self.gdrone = tk.StringVar(value="2")
        dsp = ttk.Spinbox(ig, from_=1, to=10, width=4, textvariable=self.gdrone)
        dsp.pack(side="left", padx=6)
        ib = ttk.Button(ig, text="Send this drone to X, Y", command=self.goal_drone)
        ib.pack(side="left", padx=3)
        rb = ttk.Button(ig, text="Rejoin formation", command=self.rejoin_one)
        rb.pack(side="left", padx=3)
        ra = ttk.Button(ig, text="All rejoin", command=lambda: self.ctl("rejoin all"))
        ra.pack(side="left", padx=3)
        self.course_only += [dsp, ib, rb, ra]

        self.log = scrolledtext.ScrolledText(root, state="disabled", height=16)
        self.log.pack(fill="both", expand=True, padx=8, pady=8)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.drain()
        self.apply_mode()

    # ------------------------------------------------------------ helpers
    def is_course(self):
        return self.mode.get() in (MODE_COURSE, MODE_SLAM, MODE_SMAP)

    def apply_mode(self):
        flag = "!disabled" if self.is_course() else "disabled"
        for w in self.course_only:
            w.state([flag])

    def say(self, text):
        self.q.put(text)

    def drain(self):
        try:
            while True:
                line = self.q.get_nowait()
                self.log.config(state="normal")
                self.log.insert("end", line + "\n")
                if int(self.log.index("end-1c").split(".")[0]) > 3000:
                    self.log.delete("1.0", "1000.0")
                self.log.see("end")
                self.log.config(state="disabled")
        except queue.Empty:
            pass
        self.root.after(150, self.drain)

    def count(self):
        try:
            n = int(self.n.get())
            if 1 <= n <= (200 if self.mode.get() == MODE_SHOW else 10):
                return n
        except ValueError:
            pass
        messagebox.showerror("Drone swarm", "Enter a whole number of drones from 1 to 10.")
        return None

    def num(self, var, name, lo, hi):
        try:
            v = float(var.get())
            if lo <= v <= hi:
                return v
        except ValueError:
            pass
        messagebox.showerror("Drone swarm", "%s must be a number between %g and %g." % (name, lo, hi))
        return None

    def run(self, cmd, label=None, quiet=False):
        self.say(">>> " + (label or cmd))
        try:
            p = subprocess.Popen(
                ["wsl.exe", "bash", "-lc", cmd],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                text=True, encoding="utf-8", errors="replace", creationflags=NOWIN)
        except OSError as e:
            self.say("could not start wsl.exe: %s" % e)
            return None

        def pump():
            for line in p.stdout:
                self.say(line.rstrip())
            if not quiet:
                self.say("[done]")

        threading.Thread(target=pump, daemon=True).start()
        return p

    def ctl(self, text):
        self.run("%s/ctl.sh %s" % (S, text), "send: " + text, quiet=True)

    def kill_local(self):
        for p in (self.session, self.tail):
            if p and p.poll() is None:
                p.terminate()
        self.session = None
        self.tail = None

    # ------------------------------------------------------------ setup buttons
    def launch(self):
        n = self.count()
        if n is None:
            return
        if self.session and self.session.poll() is None:
            if not messagebox.askyesno("Drone swarm", "A swarm is already running. Stop it and start a new one?"):
                return
            self.kill_local()
        self.run("mkdir -p ~/swarm_ws/control && touch ~/swarm_ws/control/headless",
                 "run Gazebo as a background simulation", quiet=True)
        if self.showgz.get() and self.mode.get() in (MODE_COURSE, MODE_MP):
            self.root.after(15000, self.gz_open)
        if self.is_course():
            seed = self.num(self.seed, "Seed", 1, 999)
            if seed is None:
                return
            if self.mode.get() == MODE_SLAM:
                n = 1
                cmd = ("%s/stop_swarm.sh > /dev/null 2>&1; sleep 3; %s/setup_slam.sh %s %d "
                       "&& %s/start_slam.sh; tail -f /dev/null"
                       % (S, S, self.scenario.get(), int(seed), S))
            elif self.mode.get() == MODE_SMAP:
                cmd = ("%s/stop_swarm.sh > /dev/null 2>&1; sleep 3; %s/setup_swarm_map.sh %d %s %d "
                       "&& %s/start_swarm_map.sh %d; tail -f /dev/null"
                       % (S, S, n, self.scenario.get(), int(seed), S, n))
            else:
                cmd = ("%s/stop_swarm.sh > /dev/null 2>&1; sleep 3; %s/setup_env.sh %d %s %d "
                       "&& %s/start_env.sh %d; tail -f /dev/null"
                       % (S, S, n, self.scenario.get(), int(seed), S, n))
            self.session = self.run(cmd, "launch: %d drones, %s course, seed %d" % (n, self.scenario.get(), int(seed)))
            logfile = "swarm_node.log"
        elif self.mode.get() == MODE_SHOW:
            cmd = ("%s/stop_swarm.sh > /dev/null 2>&1; sleep 2; %s/start_show.sh %d; tail -f /dev/null"
                   % (S, S, n))
            self.session = self.run(cmd, "launch: light show with %d drones" % n)
            logfile = "show.log"
            if self.openstudio.get():
                self.root.after(6000, self.open_studio)
        else:
            cmd = ("%s/stop_swarm.sh > /dev/null 2>&1; sleep 3; %s/setup_swarm.sh %d "
                   "&& %s/start_swarm.sh %d; tail -f /dev/null" % (S, S, n, S, n))
            self.session = self.run(cmd, "launch: %d drones, Mission Planner leader-follower" % n)
            logfile = "follow.log"
        self.tail = self.run("tail -n 0 -F ~/swarm_ws/logs/%s" % logfile, "following the controller log", quiet=True)
        self.say("Wait until the controller reports start positions before pressing Takeoff.")

    def gz_open(self):
        self.run("pgrep -f '[g]z sim -g' > /dev/null || (nohup ~/swarm_ws/scripts/gz_view.sh "
                 "> ~/swarm_ws/logs/gzview.log 2>&1 &)", "open Gazebo window", quiet=True)

    def gz_close(self):
        self.run("pkill -f '[g]z sim -g' && echo 'Gazebo window closed (the simulation keeps running)' "
                 "|| echo 'no separate Gazebo window found (in the lidar modes the window is part of the simulation)'",
                 "close Gazebo window", quiet=True)

    def show_cmd(self, text):
        try:
            p = subprocess.Popen(
                ["wsl.exe", "bash", "-lc", "cat >> ~/swarm_ws/control/show_commands"],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                creationflags=NOWIN)
            p.communicate((text + "\n").encode("utf-8"), timeout=30)
            self.say("show: " + text)
        except Exception as e:
            self.say("could not send to the show: %s" % e)

    def open_studio(self):
        p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "SwarmShowStudio.pyw")
        if os.path.exists(p):
            os.startfile(p)
        else:
            self.say("SwarmShowStudio.pyw was not found next to the launcher.")

    def stop(self):
        self.run("%s/stop_swarm.sh" % S, "stop everything")
        self.kill_local()

    def rviz(self):
        if self.mode.get() == MODE_SHOW:
            self.run(RVIZ_CMD.replace("swarm.rviz'", "show_front.rviz'"), "reopen RViz", quiet=True)
            return
        cmd = RVIZ_CMD
        if self.mode.get() == MODE_SLAM:
            cmd = cmd.replace("swarm.rviz'", "slam.rviz --ros-args -p use_sim_time:=true'")
        if self.mode.get() == MODE_SMAP:
            cmd = cmd.replace("swarm.rviz'", "swarm_map.rviz --ros-args -p use_sim_time:=true'")
        self.run(cmd, "reopen RViz", quiet=True)

    # ------------------------------------------------------------ flight buttons
    def swarm_py(self, action, extra=""):
        n = self.count()
        if n is None:
            return
        self.run("%s && python3 ~/swarm_ws/scripts/swarm.py %s %d%s" % (VENV, action, n, extra),
                 "swarm.py " + action)

    def takeoff(self):
        if self.mode.get() == MODE_SHOW:
            self.show_cmd("launch")
            return
        if self.is_course():
            self.ctl("takeoff")
        else:
            alt = self.num(self.alt, "Altitude", 6, 60)
            if alt is not None:
                self.swarm_py("takeoff", " %g" % alt)

    def land(self):
        if self.mode.get() == MODE_SHOW:
            self.show_cmd("land")
            return
        if self.is_course():
            self.ctl("land")
        else:
            self.swarm_py("land")

    def status(self):
        if self.mode.get() == MODE_SHOW:
            self.run("tail -n 8 ~/swarm_ws/logs/show.log", "light show log")
            return
        if self.is_course():
            self.run("tail -n 8 ~/swarm_ws/logs/swarm_node.log", "controller log (last lines)")
        else:
            self.swarm_py("status")

    def set_alt(self):
        v = self.num(self.alt, "Altitude", 6, 60)
        if v is not None:
            self.ctl("altitude %g" % v)

    def set_spacing(self):
        v = self.num(self.spacing, "Spacing", 1.5, 30)
        if v is not None:
            self.ctl("spacing %g" % v)

    def set_speed(self):
        v = self.num(self.speed, "Speed", 0.5, 5)
        if v is not None:
            self.ctl("speed %g" % v)

    def formation(self, name):
        self.ctl("formation " + name)
        self.form_lbl.config(text="current: " + name)

    def goal(self):
        x = self.num(self.gx, "X", -1000, 1000)
        y = self.num(self.gy, "Y", -1000, 1000)
        if x is not None and y is not None:
            self.ctl("goal %g %g" % (x, y))

    def goal_drone(self):
        d = self.num(self.gdrone, "Drone number", 1, 10)
        x = self.num(self.gx, "X", -1000, 1000)
        y = self.num(self.gy, "Y", -1000, 1000)
        if d is not None and x is not None and y is not None:
            self.ctl("goal %d %g %g" % (int(d), x, y))

    def rejoin_one(self):
        d = self.num(self.gdrone, "Drone number", 1, 10)
        if d is not None:
            self.ctl("rejoin %d" % int(d))

    def goal_default(self):
        self.gx.set("0")
        self.gy.set("240")
        self.ctl("goal 0 240")

    def on_close(self):
        if self.session and self.session.poll() is None:
            if messagebox.askyesno("Drone swarm", "The swarm is still running. Stop it and exit?"):
                self.stop()
                self.root.after(2500, self.root.destroy)
            return
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
