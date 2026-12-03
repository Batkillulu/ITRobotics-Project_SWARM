"""Tkinter dashboard for the mBot red-light/green-light game."""

import json
import math
import os
import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox
from tkinter import ttk

from aruco_bridge import ArucoBridge, DEFAULT_HOST
from HIDCommunicationHandler import HIDCommunicationHandler


BACKGROUND = "#101827"
PANEL = "#1b2638"
MUTED = "#93a4ba"
TEXT = "#f3f6fb"
GREEN = "#25c878"
RED = "#f05252"
AMBER = "#f4b740"


def _hid_path_key(path):
	if isinstance(path, bytes):
		return os.fsdecode(path)
	return str(path)


def _mapping_file():
	config_root = os.environ.get("APPDATA")
	base_path = Path(config_root) if config_root else Path.home() / ".config"
	return base_path / "ITRobotics-Project_SWARM" / "aruco_marker_mapping.json"


def _load_marker_mapping(device_paths):
	path = _mapping_file()
	if not path.exists():
		return None
	try:
		with path.open("r", encoding="utf-8") as mapping_file:
			saved = json.load(mapping_file)
	except (OSError, ValueError) as error:
		raise RuntimeError("Could not read the saved ArUco mapping at %s." % path) \
			from error

	if not isinstance(saved, dict):
		raise RuntimeError("Saved ArUco mapping has an invalid format: %s." % path)
	devices = saved.get("devices")
	if not isinstance(devices, dict):
		raise RuntimeError("Saved ArUco mapping has an invalid format: %s." % path)
	keys = [_hid_path_key(device_path) for device_path in device_paths]
	if not all(key in devices for key in keys):
		return None
	try:
		marker_ids = [int(devices[key]) for key in keys]
	except (TypeError, ValueError) as error:
		raise RuntimeError("Saved ArUco mapping contains a non-integer marker ID.") \
			from error
	if len(set(marker_ids)) != len(marker_ids):
		return None
	return dict(enumerate(marker_ids))


def _save_marker_mapping(device_paths, mapping):
	path = _mapping_file()
	path.parent.mkdir(parents=True, exist_ok=True)
	devices = {
		_hid_path_key(device_path): mapping[robot]
		for robot, device_path in enumerate(device_paths)
	}
	try:
		with path.open("w", encoding="utf-8") as mapping_file:
			json.dump({"devices": devices}, mapping_file, indent=2)
	except OSError as error:
		raise RuntimeError("Could not save the ArUco mapping at %s." % path) \
			from error


class MarkerMappingDialog:
	def __init__(self, root, bot_count, marker_ids):
		self.result = None
		self.window = tk.Toplevel(root)
		self.window.title("Pair mBot markers")
		self.window.transient(root)
		self.window.resizable(False, False)
		self.window.protocol("WM_DELETE_WINDOW", self._cancel)

		tk.Label(
			self.window,
			text=(
				"Select the visible ArUco marker attached to each mBot.\n"
				"This pairing is saved for the connected USB dongles."
			),
			justify="left",
			padx=18,
			pady=14,
		).pack(anchor="w")
		form = tk.Frame(self.window, padx=18)
		form.pack(fill="x")
		self.selections = []
		options = tuple(str(marker_id) for marker_id in sorted(marker_ids))
		for robot in range(bot_count):
			tk.Label(form, text="mBot#%s" % (robot + 1)).grid(
				row=robot, column=0, sticky="w", padx=(0, 20), pady=4
			)
			selection = tk.StringVar()
			ttk.Combobox(
				form,
				textvariable=selection,
				values=options,
				state="readonly",
				width=16,
			).grid(row=robot, column=1, sticky="ew", pady=4)
			self.selections.append(selection)

		buttons = tk.Frame(self.window, padx=18, pady=14)
		buttons.pack(fill="x")
		tk.Button(buttons, text="Save mapping", command=self._save).pack(
			side="left"
		)
		tk.Button(buttons, text="Cancel", command=self._cancel).pack(
			side="right"
		)
		self.window.grab_set()
		root.wait_window(self.window)

	def _save(self):
		values = [selection.get() for selection in self.selections]
		if any(not value for value in values):
			messagebox.showerror(
				"Missing marker",
				"Select one marker ID for every connected mBot.",
				parent=self.window,
			)
			return
		if len(set(values)) != len(values):
			messagebox.showerror(
				"Duplicate marker",
				"Each mBot must use a different marker ID.",
				parent=self.window,
			)
			return
		self.result = dict(
			(robot, int(marker_id)) for robot, marker_id in enumerate(values)
		)
		self.window.destroy()

	def _cancel(self):
		self.window.destroy()


class GameDashboard:
	def __init__(
		self, root, rounds, send_to_all, run_game, host=DEFAULT_HOST,
		return_motion_threshold_cm=5.0,
	):
		self.root = root
		self.send_to_all = send_to_all
		self.run_game = run_game
		self.host = host
		self.events = queue.Queue()
		self.stop_event = threading.Event()
		self.mapping_response = None
		self.mapping_ready = None
		self.worker = None
		self.closing = False

		root.title("mBot Red Light / Green Light")
		root.configure(bg=BACKGROUND)
		root.geometry("760x570")
		root.minsize(700, 530)
		root.protocol("WM_DELETE_WINDOW", self.close)

		self.rounds_var = tk.StringVar(value=str(rounds))
		self.threshold_var = tk.StringVar(
			value=str(return_motion_threshold_cm)
		)
		self.phase_var = tk.StringVar(value="READY TO PLAY")
		self.round_var = tk.StringVar(value="Round - / -")
		self.message_var = tk.StringVar(
			value="Connect the mBots, then start the game."
		)
		self.cheater_var = tk.StringVar(value="No cheater detected")
		self.history_var = tk.StringVar(value="No losses recorded yet.")
		self.winner_var = tk.StringVar(value="Winner: pending")
		self.connection_var = tk.StringVar(value="Waiting to start")

		self._build_layout()
		self._draw_signal("ready")
		self.root.after(50, self._process_events)

	def _build_layout(self):
		header = tk.Frame(self.root, bg=BACKGROUND)
		header.pack(fill="x", padx=28, pady=(22, 14))
		tk.Label(
			header,
			text="mBot RED LIGHT / GREEN LIGHT",
			bg=BACKGROUND,
			fg=TEXT,
			font=("Segoe UI", 19, "bold"),
		).pack(anchor="w")
		tk.Label(
			header,
			text="Live game status",
			bg=BACKGROUND,
			fg=MUTED,
			font=("Segoe UI", 10),
		).pack(anchor="w", pady=(3, 0))

		content = tk.Frame(self.root, bg=BACKGROUND)
		content.pack(fill="both", expand=True, padx=28, pady=8)
		content.columnconfigure(0, minsize=220)
		content.columnconfigure(1, weight=1)
		content.rowconfigure(0, weight=1)

		signal_panel = tk.Frame(content, bg=PANEL, padx=16, pady=18)
		signal_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 14))
		tk.Label(
			signal_panel,
			text="TRAFFIC SIGNAL",
			bg=PANEL,
			fg=MUTED,
			font=("Segoe UI", 9, "bold"),
		).pack()
		self.signal = tk.Canvas(
			signal_panel,
			width=170,
			height=290,
			bg=PANEL,
			highlightthickness=0,
		)
		self.signal.pack(pady=(8, 0))

		info = tk.Frame(content, bg=BACKGROUND)
		info.grid(row=0, column=1, sticky="nsew")
		info.columnconfigure(0, weight=1)

		status_panel = tk.Frame(info, bg=PANEL, padx=20, pady=18)
		status_panel.grid(row=0, column=0, sticky="ew")
		self.phase_label = tk.Label(
			status_panel,
			textvariable=self.phase_var,
			bg=PANEL,
			fg=AMBER,
			font=("Segoe UI", 22, "bold"),
		)
		self.phase_label.pack(anchor="w")
		tk.Label(
			status_panel,
			textvariable=self.round_var,
			bg=PANEL,
			fg=TEXT,
			font=("Segoe UI", 12, "bold"),
		).pack(anchor="w", pady=(8, 0))
		tk.Label(
			status_panel,
			textvariable=self.message_var,
			bg=PANEL,
			fg=MUTED,
			justify="left",
			wraplength=400,
			font=("Segoe UI", 10),
		).pack(anchor="w", pady=(8, 0))

		cheater_panel = tk.Frame(info, bg=PANEL, padx=20, pady=16)
		cheater_panel.grid(row=1, column=0, sticky="ew", pady=(12, 0))
		tk.Label(
			cheater_panel,
			text="CHEATER",
			bg=PANEL,
			fg=MUTED,
			font=("Segoe UI", 9, "bold"),
		).pack(anchor="w")
		self.cheater_label = tk.Label(
			cheater_panel,
			textvariable=self.cheater_var,
			bg=PANEL,
			fg=TEXT,
			font=("Segoe UI", 18, "bold"),
			justify="left",
		)
		self.cheater_label.pack(anchor="w", pady=(4, 0))

		history_panel = tk.Frame(info, bg=PANEL, padx=20, pady=14)
		history_panel.grid(row=2, column=0, sticky="ew", pady=(12, 0))
		tk.Label(
			history_panel,
			text="NON-CHEATING LOSS HISTORY",
			bg=PANEL,
			fg=MUTED,
			font=("Segoe UI", 9, "bold"),
		).pack(anchor="w")
		tk.Label(
			history_panel,
			textvariable=self.history_var,
			bg=PANEL,
			fg=TEXT,
			justify="left",
			wraplength=400,
			font=("Segoe UI", 10),
		).pack(anchor="w", pady=(5, 0))
		tk.Label(
			history_panel,
			textvariable=self.winner_var,
			bg=PANEL,
			fg=AMBER,
			font=("Segoe UI", 10, "bold"),
		).pack(anchor="w", pady=(7, 0))
		tk.Label(
			history_panel,
			textvariable=self.connection_var,
			bg=PANEL,
			fg=MUTED,
			font=("Segoe UI", 9),
		).pack(anchor="w", pady=(6, 0))

		controls = tk.Frame(self.root, bg=BACKGROUND)
		controls.pack(fill="x", padx=28, pady=(12, 22))
		tk.Label(
			controls,
			text="Rounds",
			bg=BACKGROUND,
			fg=TEXT,
			font=("Segoe UI", 10, "bold"),
		).pack(side="left")
		self.rounds_entry = tk.Spinbox(
			controls,
			from_=1,
			to=99,
			width=4,
			textvariable=self.rounds_var,
			font=("Segoe UI", 11),
		)
		self.rounds_entry.pack(side="left", padx=(8, 18))
		tk.Label(
			controls,
			text="Stillness threshold (cm)",
			bg=BACKGROUND,
			fg=TEXT,
			font=("Segoe UI", 10, "bold"),
		).pack(side="left")
		self.threshold_entry = tk.Spinbox(
			controls,
			from_=0.1,
			to=100,
			increment=0.5,
			width=5,
			textvariable=self.threshold_var,
			font=("Segoe UI", 11),
		)
		self.threshold_entry.pack(side="left", padx=(8, 18))
		self.start_button = tk.Button(
			controls,
			text="Start game",
			command=self.start_game,
			bg=GREEN,
			fg="#07130d",
			activebackground="#55df9a",
			activeforeground="#07130d",
			relief="flat",
			padx=20,
			pady=9,
			font=("Segoe UI", 10, "bold"),
			cursor="hand2",
		)
		self.start_button.pack(side="left")
		self.close_button = tk.Button(
			controls,
			text="Close",
			command=self.close,
			bg="#334155",
			fg=TEXT,
			activebackground="#46566d",
			relief="flat",
			padx=18,
			pady=9,
			font=("Segoe UI", 10, "bold"),
			cursor="hand2",
		)
		self.close_button.pack(side="right")

	def _draw_signal(self, phase):
		self.signal.delete("all")
		self.signal.create_rectangle(
			35, 10, 135, 280, fill="#0b1019", outline="#38475a", width=2
		)
		green_fill = GREEN if phase == "green" else "#174a36"
		red_fill = RED if phase == "red" else "#572b32"
		amber_fill = AMBER if phase in ("ready", "connecting") else "#584a2b"
		self.signal.create_oval(53, 29, 117, 93, fill=red_fill, outline="")
		self.signal.create_oval(53, 112, 117, 176, fill=amber_fill, outline="")
		self.signal.create_oval(53, 195, 117, 259, fill=green_fill, outline="")
		self.signal.create_text(
			85, 61, text="STOP", fill="#ffffff" if phase == "red" else "#bc9095",
			font=("Segoe UI", 8, "bold"),
		)
		self.signal.create_text(
			85, 144, text="WAIT", fill="#ffffff" if phase in ("ready", "connecting") else "#c1ad79",
			font=("Segoe UI", 8, "bold"),
		)
		self.signal.create_text(
			85, 227, text="GO", fill="#ffffff" if phase == "green" else "#91b5a3",
			font=("Segoe UI", 8, "bold"),
		)

	def start_game(self):
		if self.worker is not None and self.worker.is_alive():
			return
		try:
			rounds = int(self.rounds_var.get())
			threshold_cm = float(self.threshold_var.get())
			if rounds < 1 or not math.isfinite(threshold_cm) or threshold_cm <= 0:
				raise ValueError
		except ValueError:
			messagebox.showerror(
				"Invalid settings",
				"Rounds must be a positive whole number and the stillness threshold must be positive.",
			)
			return

		self.stop_event = threading.Event()
		self.mapping_ready = threading.Event()
		self.mapping_response = None
		self.phase_var.set("CONNECTING")
		self.phase_label.configure(fg=AMBER)
		self.round_var.set("Waiting for mBots...")
		self.message_var.set("Connecting to mBots and collecting initial camera data.")
		self.cheater_var.set("No cheater detected")
		self.cheater_label.configure(fg=TEXT)
		self.history_var.set("No losses recorded yet.")
		self.winner_var.set("Winner: pending")
		self.connection_var.set("Connecting to mBot dongles")
		self._draw_signal("connecting")
		self.start_button.configure(state="disabled")
		self.rounds_entry.configure(state="disabled")
		self.threshold_entry.configure(state="disabled")
		self.worker = threading.Thread(
			target=self._run_game_worker,
			args=(rounds, threshold_cm, self.stop_event),
			name="mbot-game",
			daemon=True,
		)
		self.worker.start()

	def _run_game_worker(self, rounds, threshold_cm, stop_event):
		handler = None
		bridge = None
		try:
			handler = HIDCommunicationHandler()
			if handler.mBots_nb == 0:
				raise RuntimeError("No mBot dongles are connected.")

			self.send_to_all(handler, 0, 0)
			bridge = ArucoBridge(self.host, control_tank=True)
			first_snapshot = bridge.wait_for_marker_count(handler.mBots_nb)
			marker_ids = sorted(first_snapshot["markers"])
			mapping = _load_marker_mapping(handler.mBots_path)
			if (
				mapping is None
				or len(mapping) != handler.mBots_nb
				or not set(mapping.values()).issubset(marker_ids)
			):
				self.events.put(
					{
						"type": "mapping_required",
						"bot_count": handler.mBots_nb,
						"marker_ids": marker_ids,
					}
				)
				while not self.mapping_ready.wait(0.1):
					if stop_event.is_set():
						return
				mapping = self.mapping_response
				if mapping is None:
					raise RuntimeError("Marker-to-mBot pairing was cancelled.")
				if len(mapping) != handler.mBots_nb:
					raise RuntimeError("A marker ID must be assigned to every mBot.")
				if len(set(mapping.values())) != handler.mBots_nb:
					raise RuntimeError("Each mBot must have a unique marker ID.")
				_save_marker_mapping(handler.mBots_path, mapping)

			initial_snapshot = bridge.wait_for_markers(set(mapping.values()))
			self.events.put(
				{
					"type": "setup",
					"bot_count": handler.mBots_nb,
					"frame_id": initial_snapshot["frame_id"],
				}
			)
			if stop_event.is_set():
				return

			self.run_game(
				handler,
				rounds,
				on_update=lambda state: self.events.put(
					{"type": "state", "state": state}
				),
				stop_event=stop_event,
				marker_bridge=bridge,
				robot_marker_ids=mapping,
				return_motion_threshold=threshold_cm / 100.0,
			)
		except Exception as error:
			self.events.put({"type": "error", "message": str(error)})
		finally:
			cleanup_errors = []
			if bridge is not None:
				try:
					bridge.close()
				except Exception as error:
					cleanup_errors.append("Could not stop the tank bridge: %s" % error)
			if handler is not None:
				try:
					self.send_to_all(handler, 0, 0)
				except Exception as error:
					cleanup_errors.append("Could not stop all mBots: %s" % error)
				try:
					handler.closeHIDConnection()
				except Exception as error:
					cleanup_errors.append("Could not close the mBot connection: %s" % error)
			for error in cleanup_errors:
				self.events.put({"type": "error", "message": error})
			self.events.put({"type": "done"})

	def _process_events(self):
		while True:
			try:
				event = self.events.get_nowait()
			except queue.Empty:
				break

			if event["type"] == "setup":
				self.connection_var.set(
					"%s mBot(s) mapped; camera frame: %s."
					% (event["bot_count"], event["frame_id"])
				)
			elif event["type"] == "mapping_required":
				dialog = MarkerMappingDialog(
					self.root,
					event["bot_count"],
					event["marker_ids"],
				)
				self.mapping_response = dialog.result
				self.mapping_ready.set()
			elif event["type"] == "state":
				self._show_state(event["state"])
			elif event["type"] == "error":
				self.phase_var.set("ERROR")
				self.phase_label.configure(fg=RED)
				self.message_var.set(event["message"])
				self.connection_var.set("Check the mBot connection")
				self._draw_signal("ready")
			elif event["type"] == "done":
				if not self.closing:
					self.start_button.configure(state="normal")
					self.rounds_entry.configure(state="normal")
					self.threshold_entry.configure(state="normal")

		if not self.closing:
			self.root.after(50, self._process_events)

	def _show_state(self, state):
		phase = state["phase"]
		self._draw_signal(phase)
		self.round_var.set(
			"Round %s / %s"
			% (state.get("round_number", "-"), state.get("total_rounds", "-"))
		)
		self.message_var.set(state.get("message", ""))
		loss_history = state.get("loss_history", ())
		active_robots = set(state.get("active_robots", ()))
		if loss_history:
			self.history_var.set(
				"  ".join(
					(
						"mBot#%s: %s loss(es), additional cheat chance %.0f%%"
						% (robot + 1, losses, chance * 100)
						if robot in active_robots
						else "mBot#%s: %s loss(es), eliminated"
						% (robot + 1, losses)
					)
					for robot, losses, chance in loss_history
				)
			)
		else:
			self.history_var.set("No losses recorded yet.")
		if phase == "green":
			self.phase_var.set("GREEN LIGHT")
			self.phase_label.configure(fg=GREEN)
		elif phase == "red":
			self.phase_var.set("RED LIGHT")
			self.phase_label.configure(fg=RED)
		elif phase == "finished":
			self.phase_var.set("GAME COMPLETE")
			self.phase_label.configure(fg=AMBER)
			winner = state.get("winner")
			if winner is None:
				self.winner_var.set("Winner: unavailable")
			else:
				distance = dict(state.get("final_distances", ())).get(winner)
				self.winner_var.set(
					"Winner: mBot#%s%s"
					% (
						winner + 1,
						" (%.2f m)" % distance if distance is not None else "",
					)
				)
		elif phase == "scoring":
			self.phase_var.set("SCORING")
			self.phase_label.configure(fg=AMBER)
		elif phase == "stopped":
			self.phase_var.set("GAME STOPPED")
			self.phase_label.configure(fg=AMBER)

		cheaters = state.get("cheaters", ())
		if cheaters:
			self.cheater_var.set(
				"mBot#%s" % ", #".join(str(robot + 1) for robot in cheaters)
			)
			self.cheater_label.configure(fg=RED)
		elif phase == "red" and state.get("cheater_pending"):
			self.cheater_var.set("Checking...")
			self.cheater_label.configure(fg=AMBER)
		elif phase == "red":
			self.cheater_var.set("No cheater detected this round")
			self.cheater_label.configure(fg=TEXT)
		else:
			self.cheater_var.set("No cheater detected")
			self.cheater_label.configure(fg=TEXT)

	def close(self):
		if self.worker is not None and self.worker.is_alive():
			self.closing = True
			self.stop_event.set()
			self.start_button.configure(state="disabled")
			self.close_button.configure(state="disabled")
			self.message_var.set("Stopping mBots safely...")
			self.root.after(50, self._wait_for_worker)
			return
		self.root.destroy()

	def _wait_for_worker(self):
		if self.worker is not None and self.worker.is_alive():
			self.root.after(50, self._wait_for_worker)
		else:
			self.root.destroy()


def launch_dashboard(
	rounds, send_to_all, run_game, host=DEFAULT_HOST,
	return_motion_threshold_cm=5.0,
):
	root = tk.Tk()
	GameDashboard(
		root,
		rounds,
		send_to_all,
		run_game,
		host,
		return_motion_threshold_cm,
	)
	root.mainloop()
	return 0
