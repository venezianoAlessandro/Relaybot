"""Plan a route through the centers of a rectangular maze grid."""

from collections import deque
import json
import math
from pathlib import Path
from time import monotonic
import tkinter as tk
from tkinter import filedialog, ttk

import serial

MOVE_RESULTS = {
    b"MOVE,DONE": "Move complete.",
    b"MOVE,BLOCKED": "Move blocked: obstacle within 20 cm.",
    b"MOVE,NO_ECHO": "Move blocked: no front echo.",
    b"MOVE,UNSTABLE": "Move blocked: front readings disagree. Check the sensor alignment.",
    b"MOVE,STOPPED": "Robot stopped.",
    b"MOVE,LIVE_NO_ECHO": "Robot stopped during motion: live clearance echo was lost.",
}
WALL_HITS_REQUIRED = 4
HEADINGS = ("↑", "→", "↓", "←")
HEADING_STEPS = ((-1, 0), (0, 1), (1, 0), (0, -1))
TURN_STEPS = {b"L": -1, b"R": 1, b"U": 2}
SCAN_DIRECTIONS = ((180, "Left"), (90, "Center"), (0, "Right"))


def rotate_scan(dx, dy, turns):
    return ((dx, dy), (-dy, dx), (-dx, -dy), (dy, -dx))[turns]


def wall_at_point(x, y, rows, columns):
    if not (0 <= x < columns and 0 <= y < rows):
        return None
    row, col = int(y), int(x)
    distance, neighbor = min(
        (x - col, (row, col - 1)), (col + 1 - x, (row, col + 1)),
        (y - row, (row - 1, col)), (row + 1 - y, (row + 1, col)),
    )
    r, c = neighbor
    if distance <= 0.18 and 0 <= r < rows and 0 <= c < columns:
        return frozenset(((row, col), neighbor))
    return None


def find_route(rows, columns, start, goal, walls):
    previous = {start: None}
    pending = deque([start])
    while pending:
        cell = pending.popleft()
        if cell == goal:
            route = []
            while cell is not None:
                route.append(cell)
                cell = previous[cell]
            return route[::-1]
        row, col = cell
        for neighbor in ((row - 1, col), (row, col + 1),
                         (row + 1, col), (row, col - 1)):
            r, c = neighbor
            if (0 <= r < rows and 0 <= c < columns and neighbor not in previous
                    and frozenset((cell, neighbor)) not in walls):
                previous[neighbor] = cell
                pending.append(neighbor)
    return []


def route_command(current, next_cell, heading):
    step = tuple(target - origin for origin, target in zip(current, next_cell))
    turn = (HEADING_STEPS.index(step) - HEADINGS.index(heading)) % 4
    return (b"G", b"R", b"U", b"L")[turn]


class MazeEditor:
    def __init__(self, root):
        self.root = root
        self.rows = tk.StringVar(value="3")
        self.columns = tk.StringVar(value="7")
        self.mode = tk.StringVar(value="start")
        self.status = tk.StringVar()
        self.link_status = tk.StringVar(value="Radar disconnected.")
        self.command_status = tk.StringVar(value="Command link disconnected.")
        self.encoder_status = tk.StringVar(value="Encoder · waiting for ticks")
        self.port_name = tk.StringVar(value="COM3")
        self.cell_cm = tk.StringVar(value="29.5")
        self.heading = tk.StringVar(value="↑")
        self.scan_status = tk.StringVar(value="Left: — | Center: — | Right: —")
        self.line_status = tk.StringVar(value="Line sensor: waiting for data")
        self.port = None
        self.points = {}
        self.distances = {}
        self.wall_hits = {}
        self.detected_walls = set()
        self.map_finalized = False
        self.move_distance = None
        self.move_ticks = None
        self.buffer = bytearray()
        self.move_pending_until = None
        self.pending_drive = None
        self.entry_estimated = False
        self.route_active = False
        self.route_target = None
        self.route_blocked = set()
        self.drive_started = False
        self.link_check_until = None
        self.next_ping_at = 0
        self.canvas = tk.Canvas(root, width=560, height=560, bg="white", highlightthickness=0)

        settings = ttk.Frame(root, padding=8)
        settings.pack(fill="x")
        for label, variable in (("Rows", self.rows), ("Columns", self.columns)):
            ttk.Label(settings, text=label).pack(side="left")
            ttk.Spinbox(settings, from_=2, to=30, textvariable=variable, width=4).pack(
                side="left", padx=(4, 10)
            )
        ttk.Button(settings, text="Reset grid", command=self.new_grid).pack(side="left")
        ttk.Button(settings, text="Save map", command=self.save_map).pack(side="left", padx=6)
        self.finalize_button = ttk.Button(settings, text="Finalize map", command=self.toggle_finalize)
        self.finalize_button.pack(side="left")

        connection = ttk.Frame(root, padding=(8, 0, 8, 8))
        connection.pack(fill="x")
        ttk.Label(connection, text="Port or Wi-Fi URL").pack(side="left", padx=(0, 4))
        ttk.Entry(connection, textvariable=self.port_name, width=26).pack(side="left")
        self.connect_button = ttk.Button(connection, text="Connect", command=self.connect)
        self.connect_button.pack(side="left", padx=4)
        ttk.Label(connection, text="Cell (cm)").pack(side="left", padx=(8, 4))
        cell_entry = ttk.Entry(connection, textvariable=self.cell_cm, width=5)
        cell_entry.pack(side="left")
        ttk.Label(connection, text="Heading").pack(side="left", padx=(8, 4))
        heading = ttk.Combobox(connection, textvariable=self.heading,
                               values=HEADINGS, state="readonly", width=3)
        heading.pack(side="left")
        self.heading_input = heading
        self.map_inputs = [(cell_entry, "normal")]
        driving = ttk.Frame(root, padding=(8, 0, 8, 8))
        driving.pack(fill="x")
        self.drive_buttons = []
        for label, command in (("Turn left", b"L"), ("Move forward", b"G"), ("Turn right", b"R")):
            button = ttk.Button(driving, text=label, state="disabled",
                                command=lambda value=command: self.move(value))
            button.pack(side="left", padx=(0, 5))
            self.drive_buttons.append(button)
        route_button = ttk.Button(driving, text="Follow route", command=self.follow_route,
                                  state="disabled")
        route_button.pack(side="left")
        self.drive_buttons.append(route_button)
        entry_button = ttk.Button(driving, text="Enter maze", command=self.enter_maze,
                                  state="disabled")
        entry_button.pack(side="left", padx=5)
        self.drive_buttons.append(entry_button)
        self.stop_button = ttk.Button(driving, text="Stop", command=self.stop_driving,
                                      state="disabled")
        self.stop_button.pack(side="left")

        tools = ttk.Frame(root, padding=(8, 0, 8, 8))
        tools.pack(fill="x")
        for label, mode in (("Start", "start"), ("Goal", "goal"), ("Robot", "robot"), ("Walls", "wall")):
            ttk.Radiobutton(tools, text=label, variable=self.mode, value=mode).pack(side="left")
        ttk.Label(tools, text="Use Robot to correct an estimated position.").pack(
            side="left", padx=8
        )
        self.canvas.pack(padx=8)
        ttk.Label(root, textvariable=self.status, padding=8).pack(fill="x")
        ttk.Label(root, textvariable=self.link_status, padding=(8, 0, 8, 8),
                  wraplength=560).pack(fill="x")
        ttk.Label(root, textvariable=self.command_status, padding=(8, 0, 8, 8),
                  wraplength=560).pack(fill="x")
        ttk.Label(root, textvariable=self.encoder_status, padding=(8, 0, 8, 8)).pack(fill="x")
        ttk.Label(root, textvariable=self.scan_status, padding=(8, 0, 8, 8)).pack(fill="x")
        ttk.Label(root, textvariable=self.line_status, padding=(8, 0, 8, 8)).pack(fill="x")
        self.canvas.bind("<Button-1>", self.edit)
        self.new_grid()
        self.cell_cm.trace_add("write", self.reset_scan)
        self.heading.trace_add("write", self.reset_heading_scan)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(40, self.read_radar)

    def close(self):
        if self.port is not None:
            self.cancel_pending_drive()
            self.port.close()
        self.root.destroy()

    def connect(self):
        if self.port is not None:
            self.disconnect("Radar disconnected.")
            return
        endpoint = self.port_name.get().strip()
        try:
            self.port = serial.serial_for_url(endpoint, baudrate=9600,
                                              timeout=0, write_timeout=0.25)
        except (OSError, ValueError) as error:
            if endpoint.startswith("socket://"):
                self.link_status.set(f"{error}. Check the base IP address and that the PC is on its network.")
            else:
                self.link_status.set(str(error))
            return
        self.points.clear()
        self.buffer.clear()
        self.connect_button.configure(text="Disconnect")
        now = monotonic()
        self.link_check_until = now + 5
        self.next_ping_at = now + 0.8
        self.command_status.set("Checking the command link.")
        self.link_status.set("Waiting for radar data.")
        self.encoder_status.set("Encoder · waiting for data")
        self.line_status.set("Line sensor: waiting for data")

    def disconnect(self, message):
        self.cancel_pending_drive()
        self.port.close()
        self.port = None
        self.move_pending_until = None
        self.pending_drive = None
        self.link_check_until = None
        self.route_active = False
        self.route_target = None
        self.connect_button.configure(text="Connect")
        self.set_drive_state("disabled")
        self.stop_button.configure(state="disabled")
        self.link_status.set(message)
        self.command_status.set("Command link disconnected.")
        self.encoder_status.set("Encoder · disconnected")
        self.line_status.set("Line sensor: disconnected")

    def set_drive_state(self, state):
        for button in self.drive_buttons:
            button.configure(state=state)
        busy = self.move_pending_until is not None
        self.heading_input.configure(state="disabled" if busy else "readonly")
        for widget, editable_state in self.map_inputs:
            widget.configure(state="disabled" if busy or self.map_finalized else editable_state)

    def follow_route(self):
        if not self.pose_confirmed() or self.goal is None:
            self.link_status.set("Select a goal and complete Enter maze, or set the current robot position.")
            return
        try:
            valid_cell = math.isclose(self.read_cell_size(), 29.5)
        except ValueError:
            valid_cell = False
        if not valid_cell:
            self.link_status.set("Follow route is configured for 29.5 cm cells.")
            return
        self.route_active = True
        self.route_blocked.clear()
        self.continue_route()

    def continue_route(self):
        walls = self.walls | self.detected_walls | self.route_blocked
        route = find_route(*self.shape, self.robot_cell, self.goal, walls)
        if not route:
            self.finish_move("No route to the goal through the known map.")
        elif len(route) == 1:
            self.finish_move("Goal cell reached (estimated position).")
        else:
            command = route_command(route[0], route[1], self.heading.get())
            self.route_target = route[1]
            self.move(b"N" if command == b"G" else command)

    def enter_maze(self):
        heading = self.heading.get()
        if self.start is None or heading not in HEADINGS:
            self.link_status.set("Select the entrance as Start and set the heading into the maze.")
            return
        if not math.isclose(self.read_cell_size_for_entry(), 29.5):
            self.link_status.set("Enter maze is configured for 29.5 cm cells.")
            return
        row, col = self.start
        dr, dc = HEADING_STEPS[HEADINGS.index(heading)]
        rows, columns = self.shape
        if 0 <= row - dr < rows and 0 <= col - dc < columns:
            self.link_status.set("Select a boundary entrance and a heading that points into the maze.")
            return
        self.move(b"E")

    def read_cell_size_for_entry(self):
        try:
            return self.read_cell_size()
        except ValueError:
            return 0

    def move(self, command=b"G"):
        try:
            self.port.write(command)
        except OSError as error:
            self.disconnect(str(error))
            return
        self.move_pending_until = monotonic() + (8 if command in (b"E", b"N") else 2)
        self.pending_drive = command
        self.drive_started = False
        self.move_distance = self.move_ticks = None
        self.set_drive_state("disabled")
        self.stop_button.configure(state="normal")
        self.link_status.set("Waiting for the Nano to acknowledge the move.")

    def cancel_pending_drive(self):
        if self.pending_drive is not None:
            try:
                self.port.write(b"X")
            except OSError:
                pass

    def stop_driving(self):
        self.route_active = False
        self.route_target = None
        self.move(b"X")

    def read_radar(self):
        # Schedule the next poll even if the serial connection is lost.
        self.root.after(40, self.read_radar)
        if self.port is None:
            return
        try:
            self.check_command_link(monotonic())
            data = self.port.read(min(self.port.in_waiting, 4096))
        except OSError as error:
            self.disconnect(str(error))
            return

        self.buffer.extend(data)
        lines = self.buffer.split(b"\n")
        self.buffer[:] = lines.pop()
        if len(self.buffer) > 4096:
            self.buffer.clear()
        for line in lines:
            self.handle_line(bytes(line).strip())
        if self.move_pending_until is not None and monotonic() >= self.move_pending_until:
            self.cancel_pending_drive()
            self.robot_cell_confirmed = False
            self.entry_estimated = False
            self.finish_move("No move reply. Check the command link or test over USB.")
        self.draw_scan()

    def check_command_link(self, now):
        if self.link_check_until is None:
            return
        if now >= self.link_check_until:
            self.link_check_until = None
            self.command_status.set(
                "No command reply. Check the selected port and the robot's serial link."
            )
        elif now >= self.next_ping_at:
            self.port.write(b"P")
            self.next_ping_at = now + 0.73

    def finish_move(self, message):
        self.move_pending_until = None
        self.pending_drive = None
        self.route_active = False
        self.route_target = None
        self.set_drive_state("normal")
        self.stop_button.configure(state="disabled")
        self.link_status.set(message)

    def handle_line(self, line):
        if line.startswith(b"MOVE,OBSTACLE,"):
            distance = line.rsplit(b",", 1)[1].decode("ascii", errors="replace")
            self.robot_cell_confirmed = False
            self.entry_estimated = False
            self.finish_move(f"Robot stopped during motion: obstacle at {distance} cm.")
            return
        if line == b"TURN,CHECKING":
            self.move_pending_until = monotonic() + 4
            self.link_status.set("Checking diagonal and side clearance before turning.")
            return
        if line.startswith(b"TURN,BLOCKED,"):
            distance = line.rsplit(b",", 1)[1].decode("ascii", errors="replace")
            self.finish_move(f"Turn blocked: {distance} cm measured. Requires 20 cm.")
            return
        if line == b"TURN,UNRELIABLE":
            self.finish_move("Turn blocked: no reliable diagonal or side echo.")
            return
        if line.startswith(b"LINE,"):
            try:
                mask = int(line.split(b",", 1)[1])
            except ValueError:
                return
            if 0 <= mask <= 255:
                channels = "".join("●" if mask & (1 << bit) else "○" for bit in range(8))
                self.line_status.set(f"Confirmed line (left to right): {channels}")
            return
        if line == b"LINK,RELAYBOT,2":
            self.link_check_until = None
            self.command_status.set("Command link verified.")
            if self.move_pending_until is None:
                self.set_drive_state("normal")
            return
        if line.startswith(b"ENC,"):
            try:
                _, left, right = line.split(b",")
                left, right = int(left), int(right)
            except ValueError:
                return
            self.encoder_status.set(f"Encoder ticks | Left {left} | Right {right}")
            return
        if line == b"MOVE,CHECKING":
            self.move_distance = self.move_ticks = None
            if self.pending_drive not in (b"E", b"N"):
                self.move_pending_until = monotonic() + 2
            self.link_status.set("Checking the distance ahead.")
            return
        if line == b"MOVE,START":
            self.drive_started = True
            self.points.clear()
            self.robot_cell_confirmed = False
            self.entry_estimated = False
            if not self.route_active and self.pending_drive in TURN_STEPS:
                self.heading.set("")
            if self.pending_drive not in (b"E", b"N"):
                self.link_status.set("Robot moving.")
            return
        if line.startswith(b"ENTRY,") and self.pending_drive in (b"E", b"N"):
            if line == b"ENTRY,DONE":
                self.robot_cell = self.route_target if self.pending_drive == b"N" else self.start
                self.robot_cell_confirmed = True
                self.entry_estimated = True
                self.points.clear()
                if self.route_active:
                    self.continue_route()
                else:
                    self.finish_move("Entrance cell reached: line detected, position estimated from the front echo.")
            elif line == b"ENTRY,UNSTABLE":
                self.finish_move("Travel stopped: the front echo changed unexpectedly.")
            elif line == b"ENTRY,LIMIT":
                self.finish_move("Travel stopped: the robot did not measure enough forward travel.")
            elif line == b"ENTRY,NO_LINE":
                self.finish_move("Entry stopped: no black line detected. Check the line sensor.")
            elif line == b"ENTRY,LINE_LOST":
                self.finish_move("Entry stopped: the robot lost the black line.")
            elif line.startswith(b"ENTRY,PROGRESS,"):
                traveled = line.rsplit(b",", 1)[1].decode("ascii", errors="replace")
                action = "Entering maze" if self.pending_drive == b"E" else "Following route"
                self.link_status.set(f"{action}: {traveled} cm measured.")
            return
        if line.startswith(b"JOG,"):
            try:
                _, left, right = line.split(b",")
                self.move_ticks = int(left), int(right)
            except ValueError:
                self.move_ticks = None
            return
        if line in MOVE_RESULTS:
            if (line == b"MOVE,BLOCKED" and self.route_active and self.pending_drive == b"N"
                    and not self.drive_started and self.route_target is not None):
                wall = frozenset((self.robot_cell, self.route_target))
                self.route_blocked.add(wall)
                if not self.map_finalized:
                    self.detected_walls.add(wall)
                    self.draw()
                self.move(b"U")
                self.link_status.set("Blocked ahead. Turning 180 degrees and recalculating the route.")
                return
            if line == b"MOVE,DONE" and self.route_active and self.pending_drive in TURN_STEPS:
                if not self.move_ticks or min(self.move_ticks) <= 0:
                    self.finish_move("Route stopped: a wheel did not report movement during the turn.")
                    return
                turn = TURN_STEPS[self.pending_drive]
                self.heading.set(HEADINGS[(HEADINGS.index(self.heading.get()) + turn) % 4])
                self.robot_cell_confirmed = True
                self.entry_estimated = True
                self.continue_route()
                return
            message = MOVE_RESULTS[line]
            if line == b"MOVE,BLOCKED" and self.move_distance is not None:
                message = f"Move blocked: {self.move_distance:.1f} cm ahead. Requires 20 cm."
            if line == b"MOVE,DONE" and self.move_ticks is not None:
                left, right = self.move_ticks
                message = f"Motor pulse complete. Encoder ticks: left {left}, right {right}. Confirm pose to continue."
            self.finish_move(message)
        elif line.startswith(b"RADAR,"):
            self.handle_radar_reading(line)

    def handle_radar_reading(self, line):
        fields = line.split(b",")
        if len(fields) != 3:
            return
        try:
            angle = int(fields[1])
            if angle not in (0, 90, 180):
                return
            if fields[2] == b"NO_ECHO":
                self.points.pop(angle, None)
                self.distances[angle] = "No echo"
            else:
                distance = float(fields[2])
                if 0 < distance <= 420:
                    self.distances[angle] = f"{distance:.1f} cm"
                    if angle == 90 and self.move_pending_until is not None:
                        self.move_distance = distance
                    direction = math.radians(angle - 90)
                    self.points[angle] = (-distance * math.sin(direction),
                                          -distance * math.cos(direction))
                    if self.pose_confirmed():
                        self.record_hit(angle)
        except ValueError:
            return
        self.scan_status.set(" | ".join(f"{name}: {self.distances.get(angle, '—')}"
                                         for angle, name in SCAN_DIRECTIONS))
        if self.link_status.get() == "Waiting for radar data.":
            self.link_status.set("Radar data received. Set the robot heading.")

    def reset_scan(self, *_args):
        self.points.clear()
        self.wall_hits.clear()
        self.detected_walls.clear()
        self.set_map_finalized(False)
        self.draw()

    def reset_heading_scan(self, *_args):
        self.points.clear()
        self.draw()

    def toggle_finalize(self):
        if self.move_pending_until is not None:
            return
        self.set_map_finalized(not self.map_finalized)
        self.link_status.set("Map finalized. Wall updates paused." if self.map_finalized
                             else "Wall mapping resumed.")

    def set_map_finalized(self, finalized):
        self.map_finalized = finalized
        self.finalize_button.configure(text="Resume mapping" if finalized else "Finalize map")
        for widget, editable_state in self.map_inputs:
            widget.configure(state="disabled" if finalized else editable_state)

    def save_map(self):
        try:
            cell_cm = self.read_cell_size()
        except ValueError:
            self.link_status.set("Enter a valid cell size before saving.")
            return
        filename = filedialog.asksaveasfilename(
            parent=self.root, defaultextension=".json", filetypes=[("Maze map", "*.json")]
        )
        if not filename:
            return
        rows, columns = self.shape
        data = {
            "rows": rows,
            "columns": columns,
            "cell_cm": cell_cm,
            "start": self.start,
            "goal": self.goal,
            "finalized": self.map_finalized,
            "manual_walls": sorted(sorted(wall) for wall in self.walls),
            "detected_walls": sorted(sorted(wall) for wall in self.detected_walls),
        }
        try:
            Path(filename).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        except OSError as error:
            self.link_status.set(f"Could not save map: {error}")
            return
        self.link_status.set("Map saved.")

    def read_cell_size(self):
        cell = float(self.cell_cm.get().replace(",", "."))
        if not math.isfinite(cell) or cell < 1:
            raise ValueError("Cell size must be at least 1 cm.")
        return cell

    def record_hit(self, angle):
        try:
            cell = self.read_cell_size()
        except ValueError:
            return
        dx, dy = rotate_scan(*self.points[angle], HEADINGS.index(self.heading.get()))
        row, col = self.robot_cell
        x, y = col + 0.5 + dx / cell, row + 0.5 + dy / cell
        if self.map_finalized:
            return
        wall = wall_at_point(x, y, *self.shape)
        if wall is None or wall in self.detected_walls:
            return
        self.wall_hits[wall] = self.wall_hits.get(wall, 0) + 1
        if self.wall_hits[wall] == WALL_HITS_REQUIRED:
            self.detected_walls.add(wall)
            self.draw()

    def pose_confirmed(self):
        return (self.robot_cell is not None and self.robot_cell_confirmed
                and self.heading.get() in HEADINGS)

    def draw_scan(self):
        self.canvas.delete("scan")
        rows, columns = self.shape
        confirmed = self.pose_confirmed()
        if self.robot_cell is not None:
            row, col = self.robot_cell
            origin_x, origin_y = (col + 0.5) * self.size, (row + 0.5) * self.size
            self.canvas.create_oval(origin_x - 4, origin_y - 4, origin_x + 4, origin_y + 4,
                                    fill="#2563eb" if self.entry_estimated else
                                    ("#166534" if confirmed else "#b45309"),
                                    outline="", tags="scan")
        if not confirmed:
            self.canvas.create_text(8, rows * self.size - 8, anchor="sw", tags="scan",
                                    text="Confirm the Robot cell and heading to resume mapping",
                                    fill="#9a3412")
            return
        try:
            cell_cm = self.read_cell_size()
        except ValueError:
            return
        scale = self.size / cell_cm
        turns = HEADINGS.index(self.heading.get())
        offsets = (rotate_scan(dx, dy, turns) for dx, dy in self.points.values())
        points = ((origin_x + dx * scale, origin_y + dy * scale) for dx, dy in offsets)
        for x, y in points:
            if 0 <= x <= columns * self.size and 0 <= y <= rows * self.size:
                self.canvas.create_oval(x - 3, y - 3, x + 3, y + 3, fill="#ea580c",
                                        outline="", tags="scan")

    def new_grid(self):
        if self.move_pending_until is not None:
            return
        try:
            rows, columns = int(self.rows.get()), int(self.columns.get())
            if not (2 <= rows <= 30 and 2 <= columns <= 30):
                raise ValueError
        except ValueError:
            self.status.set("Enter between 2 and 30 rows and columns.")
            return
        self.shape = rows, columns
        self.size = 560 / max(self.shape)
        self.canvas.configure(height=math.ceil(rows * self.size))
        self.start = self.goal = self.robot_cell = None
        self.robot_cell_confirmed = False
        self.entry_estimated = False
        self.walls = set()
        self.mode.set("start")
        self.reset_scan()

    def edit(self, event):
        if self.move_pending_until is not None or (self.map_finalized and self.mode.get() != "robot"):
            return
        x, y = event.x / self.size, event.y / self.size
        row, col = int(y), int(x)
        rows, columns = self.shape
        if not (0 <= row < rows and 0 <= col < columns):
            return
        cell = row, col
        mode = self.mode.get()
        if mode == "start":
            self.start = self.robot_cell = cell
            self.robot_cell_confirmed = True
            self.entry_estimated = False
            self.mode.set("goal")
            self.reset_scan()
            return
        elif mode == "goal":
            self.goal = cell
        elif mode == "robot":
            self.robot_cell = cell
            self.robot_cell_confirmed = True
            self.entry_estimated = False
            self.points.clear()
        else:
            dx, dy = x - col, y - row
            distance, neighbor = min(
                (dx, (row, col - 1)), (1 - dx, (row, col + 1)),
                (dy, (row - 1, col)), (1 - dy, (row + 1, col)),
            )
            r, c = neighbor
            if distance > 0.3 or not (0 <= r < rows and 0 <= c < columns):
                return
            self.walls.symmetric_difference_update({frozenset((cell, neighbor))})
        self.draw()

    def draw(self):
        canvas, size = self.canvas, self.size
        rows, columns = self.shape
        canvas.delete("all")
        for row in range(rows):
            for col in range(columns):
                canvas.create_rectangle(
                    col * size, row * size, (col + 1) * size, (row + 1) * size,
                    outline="#cbd5e1",
                )
        canvas.create_rectangle(0, 0, columns * size, rows * size, outline="#334155", width=3)
        known_walls = self.walls | self.detected_walls
        for wall in known_walls:
            color = "#334155" if wall in self.walls else "#ea580c"
            (r1, c1), (r2, c2) = sorted(wall)
            if r1 == r2:
                canvas.create_line(c2 * size, r1 * size, c2 * size, (r1 + 1) * size,
                                   fill=color, width=4)
            else:
                canvas.create_line(c1 * size, r2 * size, (c1 + 1) * size, r2 * size,
                                   fill=color, width=4)

        if self.start is None or self.goal is None:
            self.status.set("Select the start and goal cells.")
        else:
            route = find_route(rows, columns, self.start, self.goal, known_walls)
            if len(route) > 1:
                centers = [(col + 0.5, row + 0.5) for row, col in route]
                canvas.create_line(*(position * size for point in centers for position in point),
                                   fill="#2563eb", width=4)
            self.status.set(f"Provisional route: {len(route) - 1} steps." if route
                            else "No route from start to goal.")

        for cell, label, color in ((self.start, "S", "#166534"), (self.goal, "G", "#9f1239")):
            if cell is not None:
                row, col = cell
                canvas.create_text((col + 0.5) * size, (row + 0.5) * size,
                                   text="S/G" if self.start == self.goal else label,
                                   fill=color, font=("Segoe UI", 10, "bold"))
        self.draw_scan()


if __name__ == "__main__":
    window = tk.Tk()
    window.title("Relaybot Maze")
    MazeEditor(window)
    window.mainloop()
