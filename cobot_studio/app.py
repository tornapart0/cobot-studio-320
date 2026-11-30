"""Tk desktop UI. Background workers never touch Tk widgets."""
import json
import base64
import queue
import threading
import time
import traceback
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from pathlib import Path
from .core import parse_program, preview, program, angles, Move, JointMove, LIMITS, target_plan
from .viewer import ArmViewer, NAMES
from .playback import sample
from .hardware import Controller, usb_serial_port
from .camera import Camera, setup_runtime, setup_objects, setup_simulator
from .search import PointingTracker, SearchSession, fresh_frame
from .follow import FollowMapper
from .rl import load_policy, policy_plan
from .sequential import train_route, SCHEMA

EXAMPLE = '''# Degrees, six joints; workbench speed 1–10.
robot.move([0, 0, 0, 0, 0, 0], 5)
robot.move([5, 0, 0, 0, 0, 0], 5)
robot.wait(1)
robot.move([0, 0, 0, 0, 0, 0], 5)
'''


class App:
    def __init__(self, root):
        self.root = root
        self.controller = Controller()
        self.camera = Camera(Path(__file__).resolve().parent.parent)
        self.sim_direction = tk.StringVar(value='Right')
        self.sim_detector = tk.StringVar(value='Color targets')
        self.sim_mount_backup = None
        self.search_session = None
        self.search_config = None
        self.pointing = PointingTracker()
        self.search_status = tk.StringVar(value='Start the wrist camera, then point with your index finger.')
        self.search_list_key = None
        self.mirror_mapper = None
        self.mirror_neutral = None
        self.mirror_config = None
        self.mirror_run = threading.Event()
        self.mirror_enabled = False
        self.mirror_live = False
        self.camera_image = None
        self.camera_stamp = None
        self.camera_index = tk.StringVar(value='0')
        self.camera_rotation = tk.StringVar(value='0')
        self.mirror_sensitivity = tk.StringVar(value='1.0')
        self.mirror_mode = tk.StringVar(value='Wrist camera follow')
        self.mount_rpy = [tk.StringVar(value='0') for _ in range(3)]
        self.mount_xyz = [tk.StringVar(value='0') for _ in range(3)]
        self.palm_distance = tk.StringVar(value='350')
        self.follow_behavior = tk.StringVar(value='Palm pose')
        self.follow_distance = tk.BooleanVar(value=False)
        self.robot_output = tk.BooleanVar(value=False)
        self.gesture_status = tk.StringVar(value='Show a clear palm to follow.')
        self.mirror_status = tk.StringVar(value='Camera off · preview only')
        self.mirror_joints = [tk.BooleanVar(value=True) for i in range(6)]
        self.mirror_invert = [tk.BooleanVar(value=False) for _ in range(6)]
        self.events = queue.Queue()
        self.cancel = threading.Event()
        self.busy = False
        self.policy = None
        self.route_start = None
        self.route_goal = None
        self.current = (0,)*6
        self.frames = []
        self.animation = None
        self.playback = False
        self.play_position = 0.0
        root.title('Cobot Sim & Push · 320 M5 2022')
        root.geometry('1240x850')
        root.minsize(1080, 780)
        self.status = tk.StringVar(value='Simulation · disconnected')
        self.port = tk.StringVar()
        self.baud = tk.StringVar(value='115200')
        self.start_label = tk.StringVar(value='A: not set')
        self.end_label = tk.StringVar(value='B: not set')
        self.sim_speed = tk.DoubleVar(value=1.0)
        self.sim_smoothness = tk.DoubleVar(value=100)
        self.speed_label = tk.StringVar(value='1.00×')
        self.smooth_label = tk.StringVar(value='100%')
        self.arm_speed = tk.DoubleVar(value=1.0)
        self.training_iterations = tk.StringVar(value='100')
        self.verification = tk.StringVar(value='B has not been verified on hardware.')
        self.armed = tk.BooleanVar(value=False)
        self.pose_vars = [tk.DoubleVar(value=0) for _ in range(6)]
        self.pose_labels = [tk.StringVar(value='0°') for _ in range(6)]
        style = ttk.Style(root)
        # Keep standard controls and default fonts; use green accents on black.
        style.theme_use('clam')
        root.configure(background='#000000')
        root.option_add('*TCombobox*Listbox.background', '#000000')
        root.option_add('*TCombobox*Listbox.foreground', '#63e685')
        root.option_add('*TCombobox*Listbox.selectBackground', '#285d39')
        style.configure('.', background='#000000', foreground='#63e685',
                        bordercolor='#2b4935', lightcolor='#2b4935', darkcolor='#000000',
                        selectbackground='#285d39', selectforeground='#63e685')
        style.configure('TFrame', background='#000000')
        style.configure('TLabel', background='#000000')
        style.configure('TNotebook', background='#000000', borderwidth=0)
        style.configure('TNotebook.Tab', background='#000000', padding=(12, 7))
        style.map('TNotebook.Tab', background=[('selected', '#234e30'), ('active', '#1b3523')],
                  foreground=[('selected', '#63e685')])
        style.configure('TButton', background='#173b23', bordercolor='#365e42')
        style.map('TButton', background=[('pressed', '#2f6e42'), ('active', '#245632')],
                  foreground=[('disabled', '#66816e')])
        style.configure('TScale', background='#000000', troughcolor='#1c3424')
        style.configure('TCheckbutton', background='#000000', indicatorbackground='#000000')
        style.map('TCheckbutton', background=[('active', '#000000')],
                  indicatorbackground=[('selected', '#58b978')])
        style.configure('TEntry', fieldbackground='#000000', insertcolor='#63e685')
        style.configure('TCombobox', fieldbackground='#000000', background='#173b23',
                        arrowcolor='#8cdaa5')
        style.map('TCombobox', fieldbackground=[('readonly', '#000000')],
                  foreground=[('readonly', '#63e685')])
        style.configure('TSpinbox',fieldbackground='#000000',foreground='#63e685',arrowcolor='#63e685')
        style.configure('TScrollbar',background='#163b21',troughcolor='#000000',arrowcolor='#63e685')
        style.map('.',foreground=[('disabled','#39874d')])
        outer = ttk.Frame(root, padding=16)
        outer.pack(fill='both', expand=True)
        header = ttk.Frame(outer)
        header.pack(fill='x', pady=(0, 12))
        ttk.Label(outer,text='TIP WARNING · secure the base · camera + mount + tool count toward the 1 kg payload limit').pack(fill='x',pady=(0,6))
        ttk.Label(header, text='Cobot Sim & Push · Beta', style='Title.TLabel').pack(side='left')
        ttk.Label(header, textvariable=self.status).pack(side='right')

        body = ttk.Frame(outer)
        body.pack(fill='both', expand=True)
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2, minsize=420)
        body.rowconfigure(0, weight=1)
        left = ttk.Frame(body)
        left.grid(row=0, column=0, sticky='nsew', padx=(0, 16))
        self.viewer = ArmViewer(left)
        self.viewer.pack(fill='both', expand=True)
        view_row = ttk.Frame(left)
        view_row.pack(fill='x', pady=8)
        ttk.Button(view_row, text='Reset view', command=self.viewer.reset_camera).pack(side='left')
        ttk.Button(view_row, text='Show measured pose', command=lambda: self.set_pose(self.current)).pack(side='left', padx=6)
        ttk.Button(view_row, text='Replay', command=self.draw).pack(side='right')
        for title, variable, low, high, label in [
            ('Sim speed', self.sim_speed, 0.25, 4, self.speed_label),
            ('Smoothness', self.sim_smoothness, 0, 100, self.smooth_label)]:
            row = ttk.Frame(left)
            row.pack(fill='x', pady=3)
            ttk.Label(row, text=title, width=16).pack(side='left')
            ttk.Scale(row, from_=low, to=high, variable=variable,
                      command=lambda value: self.playback_labels()).pack(side='left', fill='x', expand=True)
            ttk.Label(row, textvariable=label, width=7, anchor='e').pack(side='left', padx=(8, 0))
        speed_row = ttk.Frame(left)
        speed_row.pack(fill='x', pady=4)
        ttk.Label(speed_row, text='Arm speed ×', width=16).pack(side='left')
        ttk.Spinbox(speed_row, from_=0.2, to=2.0, increment=0.1,
                    textvariable=self.arm_speed, width=6).pack(side='left')
        ttk.Label(speed_row, text='Commands stay within 1–10%').pack(side='left', padx=8)
        ttk.Label(left, text='Joint target', style='Heading.TLabel').pack(anchor='w', pady=(6, 4))
        for i, limit in enumerate(LIMITS):
            row = ttk.Frame(left)
            row.pack(fill='x', pady=3)
            ttk.Label(row, text=f'J{i+1}  {NAMES[i]}', width=16).pack(side='left')
            ttk.Scale(row, from_=-limit, to=limit, variable=self.pose_vars[i],
                      command=lambda value: self.slider_changed()).pack(side='left', fill='x', expand=True)
            ttk.Label(row, textvariable=self.pose_labels[i], width=7, anchor='e').pack(side='left', padx=(8, 0))
        pose_row = ttk.Frame(left)
        pose_row.pack(fill='x', pady=9)
        ttk.Button(pose_row, text='Zero target', command=lambda: self.set_pose((0,)*6)).pack(side='left')
        ttk.Button(pose_row, text='Add to script', command=self.add_pose).pack(side='left', padx=6)
        ttk.Button(pose_row, text='Push target…', command=self.push_target).pack(side='right')
        ttk.Label(left, text='Sliders adjust the preview. Push target sends a reviewed move over USB.',
                  wraplength=540).pack(anchor='w')

        right = ttk.Frame(body)
        right.grid(row=0, column=1, sticky='nsew')
        tabs = ttk.Notebook(right)
        tabs.pack(fill='both', expand=True)
        sim_page = ttk.Frame(tabs)
        sim_canvas = tk.Canvas(sim_page, background='#000000', highlightthickness=0, width=390)
        sim_scroll = ttk.Scrollbar(sim_page, orient='vertical', command=sim_canvas.yview)
        sim_canvas.configure(yscrollcommand=sim_scroll.set)
        sim_scroll.pack(side='right', fill='y')
        sim_canvas.pack(side='left', fill='both', expand=True)
        sim = ttk.Frame(sim_canvas, padding=12)
        sim_window = sim_canvas.create_window((0,0), window=sim, anchor='nw')
        sim.bind('<Configure>', lambda e: sim_canvas.configure(scrollregion=sim_canvas.bbox('all')))
        sim_canvas.bind('<Configure>', lambda e: sim_canvas.itemconfigure(sim_window, width=e.width))
        scripting = ttk.Frame(tabs, padding=12)
        connection = ttk.Frame(tabs, padding=12)
        tabs.add(sim_page, text='Train & simulate')
        tabs.add(scripting, text='Script')
        tabs.add(connection, text='Connect')
        self.build_mirror_tab(tabs)
        self.build_search_tab(tabs)
        ttk.Label(sim, text='1. Set start A and end B', style='Heading.TLabel').pack(anchor='w')
        ttk.Label(sim, text='Adjust the sliders, then capture each pose.', wraplength=350).pack(anchor='w', pady=6)
        poses = ttk.Frame(sim)
        poses.pack(fill='x', pady=6)
        ttk.Button(poses, text='Set start A', command=lambda: self.capture_pose('start')).pack(side='left')
        ttk.Button(poses, text='Set end B', command=lambda: self.capture_pose('goal')).pack(side='left', padx=6)
        ttk.Label(sim, textvariable=self.start_label, wraplength=350).pack(anchor='w', pady=3)
        ttk.Label(sim, textvariable=self.end_label, wraplength=350).pack(anchor='w', pady=3)
        show = ttk.Frame(sim)
        show.pack(fill='x', pady=6)
        ttk.Button(show, text='Show A', command=lambda: self.show_pose('start')).pack(side='left')
        ttk.Button(show, text='Show B', command=lambda: self.show_pose('goal')).pack(side='left', padx=6)
        ttk.Label(sim, text='2. Train A → B', style='Heading.TLabel').pack(anchor='w', pady=(14, 4))
        ttk.Label(sim, text='Iterations per batch (1–1000)').pack(anchor='w', pady=(6,0))
        ttk.Spinbox(sim, from_=1, to=1000, textvariable=self.training_iterations, width=8).pack(anchor='w', pady=4)
        ttk.Button(sim, text='Continue training', command=lambda: self.train(continue_training=True)).pack(anchor='w', pady=4)
        ttk.Button(sim, text='Train this route', command=self.train).pack(anchor='w', pady=6)
        self.reward = tk.StringVar(value='Set both poses to begin.')
        ttk.Label(sim, textvariable=self.reward, wraplength=350).pack(anchor='w', pady=6)
        ttk.Label(sim, text='3. Preview and push', style='Heading.TLabel').pack(anchor='w', pady=(14, 4))
        ttk.Button(sim, text='Simulate A → B', command=self.simulate_policy).pack(anchor='w', pady=4)
        ttk.Button(sim, text='Move arm to start A…', command=self.move_to_start).pack(anchor='w', pady=4)
        ttk.Button(sim, text='Push trained A → B…', command=self.push_route).pack(anchor='w', pady=4)
        ttk.Button(sim, text='Verify measured B', command=self.verify_goal).pack(anchor='w', pady=4)
        ttk.Label(sim, textvariable=self.verification, wraplength=350).pack(anchor='w', pady=6)
        files = ttk.Frame(sim)
        files.pack(fill='x', pady=18)
        ttk.Button(files, text='Load policy', command=self.load_policy).pack(side='left')
        ttk.Button(files, text='Save policy', command=self.save_policy).pack(side='left', padx=6)
        ttk.Label(sim, text='Up to 6 joint moves. Simulation improves move order; hardware feedback verifies B. No collision model.',
                  wraplength=350).pack(anchor='w', pady=12)

        ttk.Label(scripting, text='Motion script', style='Heading.TLabel').pack(anchor='w')
        ttk.Label(scripting, text='robot.joint(id, final_angle, speed)\nrobot.move([six angles], speed) · robot.wait(seconds)').pack(anchor='w', pady=8)
        self.editor = tk.Text(scripting, height=14, width=35, undo=True, wrap='none', background='#000000', foreground='#63e685', insertbackground='#8cdaa5', selectbackground='#285d39', selectforeground='#63e685')
        self.editor.pack(fill='both', expand=True)
        self.editor.insert('1.0', EXAMPLE)
        row = ttk.Frame(scripting)
        row.pack(fill='x', pady=8)
        for label, command in [('Open', self.open_program), ('Save', self.save_program), ('Simulate', self.preview)]:
            ttk.Button(row, text=label, command=command).pack(side='left', padx=(0, 4))
        ttk.Button(scripting, text='Push script to arm…', command=self.run_arm).pack(anchor='w', pady=4)
        ttk.Button(scripting, text='Export trajectory', command=self.save_trajectory).pack(anchor='w', pady=4)

        ttk.Label(connection, text='myCobot 320 M5 · USB', style='Heading.TLabel').pack(anchor='w')
        ttk.Label(connection, text='Select your arm’s serial port.').pack(anchor='w', pady=(16, 6))
        self.ports = ttk.Combobox(connection, textvariable=self.port, width=30)
        self.ports.pack(fill='x')
        ttk.Button(connection, text='Refresh ports', command=self.scan).pack(anchor='w', pady=8)
        ttk.Label(connection, text='Firmware baud rate').pack(anchor='w', pady=(16, 6))
        ttk.Combobox(connection, textvariable=self.baud, values=('115200', '1000000'),
                     width=12, state='readonly').pack(anchor='w')
        ttk.Button(connection, text='Connect / read joints', command=self.connect).pack(anchor='w', pady=(18, 6))
        ttk.Button(connection, text='Disconnect', command=self.disconnect).pack(anchor='w', pady=6)
        ttk.Label(connection, text='Connecting reads the arm without moving it. Python stays on this Mac.',
                  wraplength=350).pack(anchor='w', pady=18)

        footer = ttk.Frame(outer)
        footer.pack(fill='x', pady=(14, 4))
        ttk.Checkbutton(footer, text='Workspace clear · physical stop ready', variable=self.armed).pack(side='left')
        ttk.Button(footer, text='STOP', command=self.stop).pack(side='right')
        self.log = tk.Text(outer, height=3, state='disabled', wrap='word', background='#000000', foreground='#63e685')
        self.log.pack(fill='x', pady=(4, 0))
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(100, self.poll)
        root.after(80, self.mirror_tick)
        root.after(80, self.search_tick)
        root.bind('<Escape>', lambda event: self.stop(), add='+')
        self.scan()

    def build_mirror_tab(self, tabs):
        page = ttk.Frame(tabs)
        tabs.add(page,text='Mirror')
        canvas = tk.Canvas(page,background='#000000',highlightthickness=0,width=390)
        scrollbar = ttk.Scrollbar(page,orient='vertical',command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right',fill='y')
        canvas.pack(side='left',fill='both',expand=True)
        body = ttk.Frame(canvas,padding=12)
        window = canvas.create_window((0,0),window=body,anchor='nw')
        body.bind('<Configure>',lambda event: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',lambda event: canvas.itemconfigure(window,width=event.width))
        ttk.Label(body,text='Wrist camera · palm following').pack(anchor='w')
        ttk.Label(body,text='Move your palm and the whole arm follows to keep it centered. Rotate your palm to align the wrist. Keep the palm open; finger counts no longer select joints.',wraplength=350).pack(anchor='w',pady=6)
        ttk.Label(body,textvariable=self.gesture_status,wraplength=350).pack(anchor='w',pady=6)
        ttk.Button(body,text='Install camera support',command=self.install_camera).pack(anchor='w',pady=4)
        camera_row = ttk.Frame(body)
        camera_row.pack(fill='x',pady=4)
        ttk.Label(camera_row,text='Camera number').pack(side='left')
        ttk.Spinbox(camera_row,from_=0,to=10,textvariable=self.camera_index,width=4).pack(side='left',padx=6)
        ttk.Button(camera_row,text='Start',command=self.start_camera).pack(side='left')
        ttk.Button(camera_row,text='Stop',command=self.stop_camera).pack(side='left',padx=4)
        rotation_row = ttk.Frame(body)
        rotation_row.pack(fill='x',pady=4)
        ttk.Label(rotation_row,text='Camera mount rotation').pack(side='left')
        ttk.Combobox(rotation_row,textvariable=self.camera_rotation,values=('0','90','180','270'),state='readonly',width=5).pack(side='left',padx=6)
        self.camera_view = ttk.Label(body,text='Camera preview appears here',anchor='center')
        self.camera_view.pack(fill='x',pady=8)
        ttk.Label(body,textvariable=self.mirror_status,wraplength=350).pack(anchor='w',pady=4)
        ttk.Button(body,text='Set palm size and rotation reference',command=self.calibrate_mirror).pack(anchor='w',pady=4)
        sensitivity = ttk.Frame(body)
        sensitivity.pack(fill='x',pady=4)
        ttk.Label(sensitivity,text='Sensitivity ×').pack(side='left')
        ttk.Spinbox(sensitivity,from_=0.2,to=2,increment=0.1,textvariable=self.mirror_sensitivity,width=5).pack(side='left',padx=6)
        ttk.Label(body,text='Camera mounting · relative to the tool frame',wraplength=350).pack(anchor='w',pady=6)
        ttk.Label(body,text='Camera axes: X = image right, Y = image down, Z = lens forward. Enter its measured mount angles/offsets. Zero assumes camera axes match the tool frame.',wraplength=350).pack(anchor='w')
        for title,variables in (('Roll / pitch / yaw (°)',self.mount_rpy),('X / Y / Z offset (mm)',self.mount_xyz)):
            row=ttk.Frame(body)
            row.pack(fill='x',pady=4)
            ttk.Label(row,text=title).pack(side='left')
            for variable in variables:
                ttk.Entry(row,textvariable=variable,width=5).pack(side='left',padx=2)
        row=ttk.Frame(body)
        row.pack(fill='x',pady=4)
        ttk.Label(row,text='Approximate palm distance (mm)').pack(side='left')
        ttk.Entry(row,textvariable=self.palm_distance,width=6).pack(side='left',padx=4)
        ttk.Label(body,text='Following mode').pack(anchor='w')
        ttk.Combobox(body,textvariable=self.follow_behavior,
                     values=('Palm pose','Center palm'),state='readonly').pack(anchor='w',pady=4)
        ttk.Label(body,text='Center palm uses all six joints to center your hand. Rotation and distance are free.',wraplength=350).pack(anchor='w')
        ttk.Checkbutton(body,text='Follow distance using apparent palm size (approximate)',variable=self.follow_distance).pack(anchor='w',pady=4)
        ttk.Label(body,text='Distance following starts off: hand tilt can look like a distance change. Changing settings requires a new reference.',wraplength=350).pack(anchor='w')
        ttk.Checkbutton(body,text='Send hand movements to robot (off = simulation only)',variable=self.robot_output,command=self.change_mirror_output).pack(anchor='w',pady=6)
        ttk.Label(body,text='TIP WARNING: secure the base before moving. Arm mass ≈3–3.36 kg; payload limit 1 kg includes camera, mount and cables. Total mass does not establish tipping stability; link mass distribution and your mounting footprint are unknown.',wraplength=350).pack(anchor='w',pady=8)
        self.enable_mirror_button = ttk.Button(body,text='Start live hand following…',command=self.enable_mirror)
        self.enable_mirror_button.pack(anchor='w',pady=8)
        ttk.Button(body,text='Stop mirroring',command=self.stop).pack(anchor='w',pady=4)
        ttk.Label(body,text='Preview uses a virtual wrist camera; live control uses fresh measured joint positions and image feedback. Motion is bounded by joint limits, 3°/s targets and small physical steps. Stop or lost tracking ends robot output. Camera alignment and physical following need validation on your mount.',wraplength=350).pack(anchor='w',pady=8)

    def build_search_tab(self, tabs):
        panel = ttk.Frame(tabs)
        tabs.add(panel,text='Point & Search')
        canvas = tk.Canvas(panel,background='#000000',highlightthickness=0,width=390)
        scrollbar = ttk.Scrollbar(panel,orient='vertical',command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right',fill='y')
        canvas.pack(side='left',fill='both',expand=True)
        page = ttk.Frame(canvas,padding=12)
        window = canvas.create_window((0,0),window=page,anchor='nw')
        page.bind('<Configure>',lambda event:canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',lambda event:canvas.itemconfigure(window,width=event.width))
        ttk.Button(page,text='Install MuJoCo tabletop support',command=self.install_tabletop).pack(anchor='w',pady=3)
        ttk.Button(page,text='Start single-camera tabletop simulation',command=self.start_tabletop).pack(anchor='w',pady=3)
        ttk.Button(page,text='Export MuJoCo scene…',command=self.export_tabletop).pack(anchor='w',pady=3)
        row = ttk.Frame(page)
        row.pack(fill='x',pady=3)
        ttk.Label(row,text='Scripted point').pack(side='left')
        ttk.Combobox(row,textvariable=self.sim_direction,values=('Right','Left','Up','Down'),state='readonly',width=7).pack(side='left',padx=4)
        ttk.Combobox(row,textvariable=self.sim_detector,values=('Color targets','Object model'),state='readonly',width=12).pack(side='left')
        ttk.Label(page,text='Point, search, select, center').pack(anchor='w')
        ttk.Label(page,text='Extend your index finger toward one side for half a second. The camera searches up to 25° in that approximate direction. Select a detected object to center it.',wraplength=350).pack(anchor='w',pady=6)
        ttk.Button(page,text='Install object recognition',command=self.install_objects).pack(anchor='w',pady=4)
        row = ttk.Frame(page)
        row.pack(fill='x',pady=4)
        ttk.Button(row,text='Start wrist camera',command=self.start_camera).pack(side='left')
        ttk.Button(row,text='Stop camera',command=self.stop_camera).pack(side='left',padx=4)
        self.search_view = ttk.Label(page,text='Uses the same wrist camera and mounting settings as Mirror')
        self.search_view.pack(fill='x',pady=4)
        ttk.Label(page,textvariable=self.search_status,wraplength=350).pack(anchor='w',pady=6)
        ttk.Checkbutton(page,text='Robot output (off = simulate search)',variable=self.robot_output,command=self.change_mirror_output).pack(anchor='w',pady=4)
        ttk.Button(page,text='Use pointing direction and search',command=self.start_search).pack(anchor='w',pady=4)
        self.search_objects = tk.Listbox(page,height=4,background='#000000',foreground='#63e685',selectbackground='#173b23',exportselection=False)
        self.search_objects.pack(fill='x',pady=4)
        ttk.Button(page,text='Confirm selected object and center',command=self.confirm_search).pack(anchor='w',pady=4)
        ttk.Button(page,text='Stop',command=self.stop).pack(anchor='w',pady=4)
        ttk.Label(page,text='Simulation moves a virtual camera while the actual feed stays fixed. Objects enter view during a real camera sweep. This stage ends at centering; grasp position, table calibration and gripper control are pending.',wraplength=350).pack(anchor='w',pady=6)

    def export_tabletop(self):
        def export():
            from .tabletop import scene_xml
            destination = filedialog.asksaveasfilename(defaultextension='.xml',initialfile='cobot-point-search-tabletop.xml',filetypes=[('MuJoCo scene','*.xml')])
            if destination:
                Path(destination).write_text(scene_xml())
                self.note('Saved tabletop scene: '+destination)
        self.guard(export)

    def install_tabletop(self):
        def install():
            if self.camera.process is not None:
                raise ValueError('Stop the camera or simulator before installing support.')
            self.task(lambda:setup_simulator(self.camera.root))
        self.guard(install)

    def start_tabletop(self):
        def start():
            if self.busy:
                raise ValueError('Stop the current movement first.')
            self.stop_camera()
            self.robot_output.set(False)
            self.mirror_mapper = None
            self.search_session = None
            self.pointing = PointingTracker()
            self.sim_mount_backup = ([v.get() for v in self.mount_rpy],[v.get() for v in self.mount_xyz],self.camera_rotation.get())
            for variable,value in zip(self.mount_rpy,(-90,0,0)):
                variable.set(str(value))
            for variable in self.mount_xyz:
                variable.set('0')
            self.camera_rotation.set('0')
            self.viewer.set_pose((0,)*6)
            self.camera.start_simulation()
            self.search_status.set('MuJoCo · scripted pointing and RGB detection · one wrist camera')
        self.guard(start)

    def install_objects(self):
        def install():
            if self.camera.process is not None:
                raise ValueError('Stop the camera before installing object recognition.')
            self.task(lambda: setup_objects(self.camera.root))
        self.guard(install)

    def start_search(self):
        def start():
            if self.busy:
                raise ValueError('Stop the current movement first.')
            packet,error = self.camera.packet()
            if error:
                raise ValueError(error)
            fresh_frame(packet,time.monotonic())
            if not packet.get('object_model'):
                raise ValueError('Install object recognition, then restart the camera.')
            if not self.pointing.update(packet,time.monotonic()):
                raise ValueError('Hold a clear sideways index-finger point for half a second.')
            _,rpy,xyz,_,_,image_rotation,_ = self.mirror_settings()
            anchor = self.current if self.robot_output.get() else self.viewer.pose
            self.search_session = SearchSession(anchor,self.pointing.direction,time.monotonic(),rpy,xyz,image_rotation)
            if self.camera.simulation:
                self.search_session.hardware = True
            self.search_config = self.mirror_settings()
            self.search_list_key = None
            self.mirror_mapper = None
            if self.animation is not None:
                self.root.after_cancel(self.animation)
                self.animation = None
            self.start_search_output()
        self.guard(start)

    def start_search_output(self):
        if self.camera.simulation:
            self.robot_output.set(False)
            return
        if not self.robot_output.get():
            self.search_status.set('Simulation search started · camera feed remains fixed')
            return
        if not self.controller.robot or not self.armed.get():
            self.search_session.state = 'stopped'
            raise ValueError('Connect/read the robot and check the workspace acknowledgment first.')
        if not messagebox.askyesno('Move wrist camera','Start a bounded camera search or center the confirmed object? Check camera mounting settings and clear the arm sweep. Keep the physical stop ready.'):
            self.search_session.state = 'stopped'
            return
        session = self.search_session
        self.task(lambda: self.controller.search(session,self.camera,self.cancel,
                  lambda pose:self.events.put(('pose',pose))))

    def confirm_search(self):
        def confirm():
            if self.busy or self.search_session is None:
                raise ValueError('Finish the search and select a candidate first.')
            if self.mirror_settings() != self.search_config:
                raise ValueError('Camera settings changed. Start a new search.')
            selection = self.search_objects.curselection()
            if not selection:
                raise ValueError('Select the intended object from the list.')
            packet,error = self.camera.packet()
            if error:
                raise ValueError(error)
            self.search_session.confirm(selection[0],packet,time.monotonic())
            self.start_search_output()
        self.guard(confirm)

    def search_tick(self):
        if self.camera.simulation:
            try:
                self.camera.set_simulation(self.viewer.pose,self.sim_direction.get(),self.sim_detector.get())
            except ValueError as exc:
                self.search_status.set(str(exc))
        packet,error = self.camera.packet()
        if self.camera_image is not None:
            self.search_view.configure(image=self.camera_image,text='')
        ready = self.pointing.update(packet,time.monotonic())
        session = self.search_session
        if session is not None:
            if not self.busy and session.state in ('searching','centering'):
                try:
                    if self.mirror_settings() != self.search_config:
                        raise ValueError('Camera settings changed. Start a new search.')
                    if error:
                        raise ValueError(error)
                    target = session.target(packet,time.monotonic(),pose=self.viewer.pose if self.camera.simulation else None)
                    self.viewer.set_pose(target)
                except ValueError as exc:
                    session.state = 'stopped'
                    session.status = str(exc)
            if session.state == 'choose' and self.search_list_key != id(session.candidates):
                self.search_objects.delete(0,'end')
                for index,item in enumerate(session.candidates):
                    self.search_objects.insert('end',f"{index+1}. {item['label']} ({item['score']:.0%})")
                self.search_list_key = id(session.candidates)
            self.search_status.set(('MuJoCo · ' if self.camera.simulation else 'Robot · ' if session.hardware else 'Simulation · ')+session.status)
        else:
            self.search_status.set(error or ('Pointing direction ready · press Search' if ready else 'Show a sideways index-finger point for half a second.'))
        self.root.after(80,self.search_tick)

    def mirror_settings(self):
        return (float(self.mirror_sensitivity.get()),tuple(float(v.get()) for v in self.mount_rpy),
                tuple(float(v.get()) for v in self.mount_xyz),float(self.palm_distance.get()),
                self.follow_distance.get(),int(self.camera_rotation.get()),
                self.follow_behavior.get() == 'Center palm')

    def install_camera(self):
        def install():
            if self.camera.process is not None:
                raise ValueError('Stop the camera before installing camera support.')
            self.task(lambda: setup_runtime(self.camera.root))
        self.guard(install)

    def start_camera(self):
        def start():
            if self.busy:
                raise ValueError('Finish the current operation first.')
            self.camera.start(int(self.camera_index.get()),int(self.camera_rotation.get()))
            self.mirror_status.set('Starting camera. macOS may ask for Camera permission.')
        self.guard(start)

    def stop_camera(self):
        self.mirror_run.clear()
        self.mirror_enabled = False
        self.mirror_mapper = None
        self.mirror_neutral = None
        if self.search_session is not None:
            self.search_session.state = 'stopped'
            self.search_session.status = 'Camera stopped'
        self.cancel.set()
        self.camera.stop()
        if self.sim_mount_backup is not None:
            rpy,xyz,rotation = self.sim_mount_backup
            for variable,value in zip(self.mount_rpy,rpy):
                variable.set(value)
            for variable,value in zip(self.mount_xyz,xyz):
                variable.set(value)
            self.camera_rotation.set(rotation)
            self.sim_mount_backup = None
        self.mirror_status.set('Camera off · preview only')
        self.camera_view.configure(image='',text='Camera off')
        self.camera_image = None

    def calibrate_mirror(self):
        def calibrate():
            if self.busy:
                raise ValueError('Stop movement before calibrating.')
            self.search_session = None
            self.mirror_enabled = False
            self.mirror_neutral = self.camera.sample()
            sensitivity,rpy,xyz,distance,depth,image_rotation,center_only=self.mirror_settings()
            self.mirror_mapper = FollowMapper(self.mirror_neutral,self.current,sensitivity,rpy,xyz,distance,depth,image_rotation=image_rotation,center_only=center_only)
            self.mirror_config = self.mirror_settings()
            self.mirror_status.set('Palm reference saved · move your hand to preview following.')
        self.guard(calibrate)

    def mirror_tick(self):
        packet,error = self.camera.packet()
        tracking = False
        if packet and packet.get('captured_at') != self.camera_stamp:
            self.camera_stamp = packet['captured_at']
            try:
                self.camera_image = tk.PhotoImage(data=base64.b64decode(packet['ppm']),format='PPM')
                self.camera_view.configure(image=self.camera_image,text='')
            except tk.TclError:
                self.mirror_status.set('Camera frame display failed.')
        try:
            sample = self.camera.sample()
            tracking = True
            self.gesture_status.set('Palm tracked · move left/right/up/down or rotate')
        except ValueError:
            self.gesture_status.set('No clear hand · movement paused')
        if self.mirror_mapper and not self.busy:
            try:
                if self.mirror_settings() != self.mirror_config:
                    raise ValueError('Mapping settings changed. Calibrate again.')
                target = self.mirror_mapper.target(self.camera.sample(),time.monotonic())
                selected = tuple(v.get() for v in self.mirror_joints)
                target = tuple(q if use else a for q,use,a in zip(target,selected,self.mirror_mapper.anchor))
                if self.animation is not None:
                    self.root.after_cancel(self.animation)
                    self.animation = None
                self.viewer.set_pose(target)
                self.mirror_status.set(('Simulation · ' if not self.robot_output.get() else 'Robot output selected · press Start · ')+self.mirror_mapper.status)
            except ValueError as exc:
                self.mirror_run.clear()
                self.mirror_enabled = False
                # Keep the neutral reference. Freeze preview and require explicit
                # re-enabling after tracking resumes; never auto-resume hardware.
                self.mirror_status.set(str(exc))
        elif not self.busy:
            if error:
                self.mirror_status.set(error)
            elif tracking:
                self.mirror_status.set('Hand tracked · calibrate neutral hand first.')
            elif self.camera.process is not None:
                self.mirror_status.set('Show one clear palm to the camera.')
        can_enable = (self.robot_output.get() and tracking and self.mirror_neutral is not None and self.controller.robot
                      and self.armed.get() and not self.busy)
        self.enable_mirror_button.state(['!disabled'] if can_enable else ['disabled'])
        self.root.after(80,self.mirror_tick)

    def change_mirror_output(self):
        # Switching off cancels an active stream; switching on never starts one.
        self.mirror_run.clear()
        self.mirror_enabled = False
        if self.mirror_live or (self.busy and self.search_session is not None):
            self.cancel.set()
        if self.search_session is not None:
            self.search_session.state = 'stopped'
            self.search_session.status = 'Output changed. Start a new search.'
        self.mirror_status.set('Simulation only' if not self.robot_output.get() else 'Robot output selected · press Start to move')

    def enable_mirror(self):
        def enable():
            if self.camera.simulation:
                raise ValueError('Stop the simulator and start the real wrist camera before robot output.')
            if not self.robot_output.get():
                raise ValueError('Robot output is off. Hand movements control simulation only.')
            if self.busy or not self.controller.robot or not self.armed.get() or self.mirror_neutral is None:
                raise ValueError('Connect the arm, calibrate your neutral hand, and check the workspace acknowledgment.')
            self.camera.sample()
            current_config = self.mirror_settings()
            if current_config != self.mirror_config:
                raise ValueError('Mapping settings changed. Calibrate again before enabling.')
            if not any(variable.get() for variable in self.mirror_joints):
                raise ValueError('Select at least one hardware joint.')
            if messagebox.askyesno('Enable hand mirroring', 'Start wrist-camera hand following?\nConfirm the camera mount settings match the robot. The arm moves to center your palm using the selected following mode. Start with small hand motions and check directions. Stop or tracking loss ends motion. Keep the physical stop ready.'):
                self.mirror_enabled = True
                self.start_mirror()
        self.guard(enable)

    def start_mirror(self):
        def start():
            if not self.mirror_enabled or not self.armed.get() or self.busy or self.mirror_neutral is None:
                raise ValueError('Connect, calibrate and start live mirroring first.')
            self.camera.sample()
            enabled = tuple(v.get() for v in self.mirror_joints)
            signs = tuple(-1 if v.get() else 1 for v in self.mirror_invert)
            sensitivity = float(self.mirror_sensitivity.get())
            if self.mirror_settings() != self.mirror_config:
                raise ValueError('Mapping settings changed. Recalibrate before moving.')
            neutral = self.mirror_neutral
            mapper = self.mirror_mapper
            reference = mapper.anchor
            mapping_mode = self.mirror_mode.get()
            self.mirror_run.set()
            self.mirror_live = True
            self.mirror_enabled = False
            def run():
                try:
                    return self.controller.mirror(self.camera,neutral,self.mirror_run,self.cancel,
                        lambda q: self.events.put(('pose',q)),enabled,sensitivity,signs,
                        progress=lambda state: self.events.put(('mirror_state',state)),reference_pose=reference,mapping_mode=mapping_mode,mapping_state=mapper)
                finally:
                    self.mirror_live = False
            self.task(run)
        self.guard(start)

    def target_pose(self):
        return angles([round(v.get(), 1) for v in self.pose_vars])

    def set_pose(self, pose):
        for variable, value in zip(self.pose_vars, pose):
            variable.set(value)
        self.slider_changed()

    def slider_changed(self):
        # Sliders never issue hardware commands.
        if self.animation is not None:
            self.root.after_cancel(self.animation)
            self.animation = None
        self.playback = False
        pose = self.target_pose()
        for label, value in zip(self.pose_labels, pose):
            label.set(f'{value:+.1f}°')
        self.viewer.set_pose(pose)

    def add_pose(self):
        self.editor.insert('end', program([Move(self.target_pose(), 5)]))
        self.editor.see('end')
        self.note('Target added to script.')

    def push_target(self):
        self.guard(lambda: self.send_plan(target_plan(self.current, self.target_pose())))

    def capture_pose(self, which):
        def capture():
            if self.busy:
                raise ValueError('Wait for training or movement to finish before changing A or B.')
            setattr(self, 'route_'+which, self.target_pose())
            self.policy = None
            self.verification.set('Poses changed. B is not verified.')
            self.reward.set('Poses changed. Train this route before pushing.')
            self.update_pose_labels()
        self.guard(capture)

    def update_pose_labels(self):
        for label, pose, name in [(self.start_label, self.route_start, 'A'),
                                  (self.end_label, self.route_goal, 'B')]:
            label.set(f'{name}: '+(', '.join(f'{v:g}°' for v in pose) if pose is not None else 'not set'))

    def show_pose(self, which):
        def show():
            pose = getattr(self, 'route_'+which)
            if pose is None:
                raise ValueError('Set this pose with the sliders first.')
            self.set_pose(pose)
        self.guard(show)

    def route(self):
        if self.route_start is None or self.route_goal is None:
            raise ValueError('Set both start A and end B with the sliders first.')
        return self.route_start, self.route_goal

    def trained_route(self):
        start, goal = self.route()
        if not self.policy or self.policy.get('schema') != SCHEMA or self.policy.get('start') != list(start) or self.policy.get('goal') != list(goal):
            raise ValueError('Train a policy for these exact A and B poses first.')
        return policy_plan(self.policy, start, goal)

    def simulate_policy(self):
        self.generate()

    def move_to_start(self):
        def move():
            start, _ = self.route()
            self.send_plan(target_plan(self.current, start))
        self.guard(move)

    def push_route(self):
        def push():
            plan = self.trained_route()
            self.send_plan(plan, required_start=self.route_start, expected_goal=self.route_goal)
        self.guard(push)

    def playback_labels(self):
        self.speed_label.set(f'{self.sim_speed.get():.2f}×')
        self.smooth_label.set(f'{self.sim_smoothness.get():.0f}%')

    def animate(self):
        self.animation = None
        now = time.monotonic()
        elapsed = max(0, now-self.play_time)
        self.play_time = now
        # 1× retains the original 40 ms per preview interval; rendering is 60 Hz.
        self.play_position = min(len(self.frames)-1,
                                 self.play_position+elapsed*self.sim_speed.get()/0.04)
        self.viewer.set_pose(sample(self.frames, self.play_position, self.sim_smoothness.get()/100))
        if self.play_position >= len(self.frames)-1:
            self.playback = False
            return
        self.animation = self.root.after(16, self.animate)

    def note(self, message):
        self.log.configure(state='normal')
        self.log.insert('end', str(message)+'\n')
        self.log.see('end')
        self.log.configure(state='disabled')

    def task(self, action):
        if self.busy:
            raise ValueError('Wait for the current operation, or press STOP.')
        self.busy = True
        self.mirror_enabled = False
        self.cancel.clear()
        def work():
            try:
                result = action()
                self.events.put(('done', result))
            except Exception as exc:
                traceback.print_exc()
                self.events.put(('error', str(exc)))
        threading.Thread(target=work, daemon=True).start()

    def poll(self):
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind in ('done', 'error'):
                    self.busy = False
                    self.armed.set(False)
                    if kind == 'error':
                        self.note('Error: '+value)
                    elif isinstance(value, tuple) and len(value) == 6:
                        self.current = value
                        self.set_pose(value)
                        self.note('Measured joints: '+str(value))
                    elif isinstance(value, dict) and value.get('kind') == 'verification':
                        self.current = angles(value['measured'])
                        self.viewer.set_pose(self.current)
                        maximum = max(value['joint_errors'])
                        outcome = 'Matched B' if value['matched'] else 'B NOT matched'
                        self.verification.set(f"{outcome}: max joint error {maximum:.2f}°; model flange error {value['model_error_mm']:.2f} mm.")
                        if self.policy and self.policy.get('goal') == value['goal']:
                            self.policy['last_verification'] = value
                        self.note(self.verification.get())
                    elif isinstance(value, dict):
                        self.policy = value
                        self.reward.set(f"{value['iterations']} iterations · order "+' → '.join('J'+str(j) for j in value['order'])+f"\nReward {value['initial_reward']:.0f} → {value['final_reward']:.0f}")
                    else:
                        self.note(value or 'Operation complete.')
                    self.status.set('USB connected' if self.controller.robot else 'Simulation · disconnected')
                elif kind == 'mirror_state':
                    self.mirror_status.set(value)
                elif kind == 'pose':
                    self.current = value
                    self.viewer.set_pose(value)
        except queue.Empty:
            pass
        self.root.after(100, self.poll)

    def scan(self):
        import glob
        ports = sorted(glob.glob('/dev/cu.*'),key=lambda port:(not usb_serial_port(port),port))
        self.ports['values'] = ports
        if ports and (self.port.get() not in ports or (not usb_serial_port(self.port.get()) and usb_serial_port(ports[0]))):
            self.port.set(ports[0])

    def connect(self):
        def start():
            port, baud = self.port.get(), int(self.baud.get())
            self.task(lambda: self.controller.read() if self.controller.robot else self.controller.connect(port, baud))
        self.guard(start)

    def disconnect(self):
        self.guard(lambda: self.task(self.controller.close))

    def plan(self):
        return parse_program(self.editor.get('1.0', 'end'))

    def preview(self):
        def start():
            self.frames = preview(self.plan(), self.current)
            self.draw()
            self.note(f'Validated {len(self.frames)} preview steps from {self.current}.')
        self.guard(start)

    def draw(self):
        if self.animation is not None:
            self.root.after_cancel(self.animation)
        self.animation = None
        if self.busy:
            self.note('Wait for the current operation before replaying.')
            return
        if not self.frames:
            self.note('Simulate a route or script first.')
            return
        self.play_position = 0.0
        self.play_time = time.monotonic()
        self.playback = True
        self.viewer.set_pose(self.frames[0])
        self.animation = self.root.after(16, self.animate)

    def train(self, continue_training=False):
        def begin():
            start, goal = self.route()
            count = int(self.training_iterations.get())
            previous = self.policy if continue_training else None
            if continue_training and (not previous or previous.get('schema') != SCHEMA):
                raise ValueError('Train this route once before continuing.')
            self.reward.set('Training joint order A → B…')
            self.task(lambda: train_route(start, goal, count, previous=previous, cancel=self.cancel)[0])
        self.guard(begin)

    def verify_goal(self):
        def verify():
            _, goal = self.route()
            self.task(lambda: self.controller.verify(goal))
        self.guard(verify)

    def load_policy(self):
        def load():
            path = filedialog.askopenfilename(filetypes=[('JSON policy', '*.json')])
            if path:
                if self.busy:
                    raise ValueError('Wait for the current operation to finish.')
                self.policy = load_policy(path)
                if 'start' in self.policy:
                    self.route_start = angles(self.policy['start'])
                    self.route_goal = angles(self.policy['goal'])
                    self.update_pose_labels()
                    self.reward.set('A → B policy loaded. Simulate before pushing.')
                else:
                    self.reward.set('Legacy policy has no saved A/B. Set poses and train this route.')
        self.guard(load)

    def save_policy(self):
        def save():
            if not self.policy:
                raise ValueError('Train or load a policy first.')
            self.save_text(json.dumps(self.policy, indent=2), '.json')
        self.guard(save)

    def generate(self):
        def generate():
            plan = self.trained_route()
            self.editor.delete('1.0', 'end')
            self.editor.insert('1.0', '# Start A: '+repr(list(self.route_start))+'\n'+program(plan))
            self.frames = preview(plan, self.route_start)
            self.draw()
            self.note('Trained A → B route simulated and saved in the script editor.')
        self.guard(generate)

    def open_program(self):
        def load():
            path = filedialog.askopenfilename(filetypes=[('Python plan', '*.py')])
            if path:
                text = Path(path).read_text()
                parse_program(text)
                self.editor.delete('1.0', 'end')
                self.editor.insert('1.0', text)
        self.guard(load)

    def save_text(self, text, extension):
        path = filedialog.asksaveasfilename(defaultextension=extension)
        if path:
            Path(path).write_text(text)

    def save_program(self):
        self.guard(lambda: self.save_text(program(self.plan()), '.py'))

    def save_trajectory(self):
        def save():
            frames = preview(self.plan(), self.current)
            self.save_text(json.dumps({'schema': 'cobot-joint-preview-v1', 'units': 'degrees',
                                       'start': self.current, 'frames': frames}, indent=2), '.json')
        self.guard(save)

    def send_plan(self, plan, required_start=None, expected_goal=None):
        if self.busy:
            raise ValueError('Wait for the current operation, or press STOP.')
        if not self.controller.robot or not self.armed.get():
            raise ValueError('Connect USB and check the workspace acknowledgment first.')
        preview(plan, self.current)
        modifier = self.arm_speed.get()
        if not 0.2 <= modifier <= 2:
            raise ValueError('Arm speed modifier must be 0.2×–2×.')
        if not plan and expected_goal is None:
            raise ValueError('There are no movement commands.')
        if not messagebox.askyesno('Move real arm', 'Send this plan over USB at speed 1–10?\nKeep the physical emergency stop ready.'):
            return
        if self.animation is not None:
            self.root.after_cancel(self.animation)
            self.animation = None
        self.playback = False
        self.task(lambda: self.controller.run(plan, self.cancel, lambda q: self.events.put(('pose', q)), required_start=required_start, speed_modifier=modifier, expected_goal=expected_goal))

    def run_arm(self):
        def run():
            plan = self.plan()
            if self.policy and self.policy.get('schema') == SCHEMA and plan == self.trained_route():
                self.send_plan(plan, required_start=self.route_start, expected_goal=self.route_goal)
            else:
                self.send_plan(plan)
        self.guard(run)

    def stop(self):
        if self.search_session is not None:
            self.search_session.state = 'stopped'
            self.search_session.status = 'Stopped'
        self.mirror_run.clear()
        self.mirror_enabled = False
        self.mirror_mapper = None
        self.mirror_neutral = None
        if self.animation is not None:
            self.root.after_cancel(self.animation)
            self.animation = None
        self.playback = False
        self.cancel.set()
        self.armed.set(False)
        self.note('Cancel requested. Hardware worker sends stop after its current serial call. Use the physical stop if needed.')

    def close(self):
        self.stop()
        if self.busy:
            self.note('Wait for operation to stop before closing.')
            return
        try:
            self.camera.stop()
            self.controller.close()
        finally:
            self.root.destroy()

    def guard(self, action):
        try:
            action()
        except Exception as exc:
            traceback.print_exc()
            self.note('Error: '+str(exc))


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == '__main__':
    main()
