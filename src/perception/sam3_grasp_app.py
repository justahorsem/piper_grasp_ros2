from __future__ import annotations

import os
import threading
import time

import cv2
from PIL import Image, ImageTk
import tkinter as tk
from tkinter import ttk
import torch
import numpy as np

from .geometry import apply_masks_overlay, depth_to_colormap, depth_to_scene_points, save_segmentation_outputs, visualize_3d
from .graspnet_runner import GRASPNET_AVAILABLE, GRASPNET_IMPORT_ERROR, GraspNetRunner, resolve_graspnet_checkpoint, save_grasp_results
from .realsense_rgbd import RealSenseRGBDCamera
from .sam3_segmenter import SAM3Segmenter


class SAM3D435App:
    """Interactive app for D435 preview, SAM3 segmentation, point clouds, and GraspNet inference."""

    def __init__(self, width=1280, height=720, output_dir="output", clip_max=3.0, graspnet_checkpoint="", sam3_checkpoint="", grasp_device="cuda", grasp_num_point=20000, grasp_topk=50, grasp_voxel_size=0.01, grasp_collision_thresh=0.01, grasp_approach_dist=0.05):
        self.output_dir = output_dir
        self.clip_max = clip_max

        self.frozen = False
        self.frozen_color = None
        self.frozen_depth_raw = None
        self.frozen_depth_meters = None
        self.result = None
        self.pointclouds = []
        self.grasp_groups = []
        self.running = True
        self.processing = False
        self.show_depth = False
        self.grasp_processing = False

        self.segmenter = SAM3Segmenter(device="cuda", checkpoint_path=sam3_checkpoint)
        self.camera = RealSenseRGBDCamera(width=width, height=height, fps=30, clip_max=clip_max)
        self.camera.start()

        self.display_w = self.camera.width
        self.display_h = self.camera.height

        self.graspnet = None
        self.graspnet_ready = False
        resolved_checkpoint = resolve_graspnet_checkpoint(graspnet_checkpoint)
        if resolved_checkpoint:
            try:
                self.graspnet = GraspNetRunner(
                    checkpoint_path=resolved_checkpoint,
                    device=grasp_device,
                    num_point=grasp_num_point,
                    topk=grasp_topk,
                    voxel_size=grasp_voxel_size,
                    collision_thresh=grasp_collision_thresh,
                    approach_dist=grasp_approach_dist,
                )
                self.graspnet_ready = True
                self.graspnet_status = f"GraspNet ready ({os.path.basename(resolved_checkpoint)})"
            except Exception as exc:
                self.graspnet_status = f"GraspNet load failed: {exc}"
        else:
            self.graspnet_status = "GraspNet checkpoint not provided" if GRASPNET_AVAILABLE else f"GraspNet import failed: {GRASPNET_IMPORT_ERROR}"

        self._build_gui()

    def _build_gui(self):
        self.root = tk.Tk()
        self.root.title("SAM 3 + D435 + GraspNet")
        self.root.protocol("WM_DELETE_WINDOW", self.on_quit)

        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        self.canvas = tk.Canvas(main_frame, width=self.display_w, height=self.display_h, bg="black")
        self.canvas.pack(side=tk.TOP, pady=(0, 5))

        controls = ttk.Frame(main_frame)
        controls.pack(side=tk.TOP, fill=tk.X)
        ttk.Label(controls, text="Prompt:", font=("Arial", 12)).pack(side=tk.LEFT, padx=(0, 5))

        self.text_var = tk.StringVar(value="")
        self.text_entry = ttk.Entry(controls, textvariable=self.text_var, width=25, font=("Arial", 13))
        self.text_entry.pack(side=tk.LEFT, padx=(0, 8))
        self.text_entry.bind("<Return>", lambda e: self.on_segment())
        self.text_entry.bind("<Escape>", lambda e: self.root.focus_set())

        self.freeze_btn = ttk.Button(controls, text="Freeze", command=self.on_freeze, width=10)
        self.freeze_btn.pack(side=tk.LEFT, padx=2)
        self.seg_btn = ttk.Button(controls, text="Segment", command=self.on_segment, width=10)
        self.seg_btn.pack(side=tk.LEFT, padx=2)
        self.grasp_btn = ttk.Button(controls, text="Grasp", command=self.on_grasp, width=9)
        self.grasp_btn.pack(side=tk.LEFT, padx=2)
        self.view3d_btn = ttk.Button(controls, text="View 3D", command=self.on_view3d, width=10)
        self.view3d_btn.pack(side=tk.LEFT, padx=2)
        self.depth_btn = ttk.Button(controls, text="Depth", command=self.toggle_depth, width=8)
        self.depth_btn.pack(side=tk.LEFT, padx=2)
        self.reset_btn = ttk.Button(controls, text="Reset", command=self.on_reset, width=8)
        self.reset_btn.pack(side=tk.LEFT, padx=2)
        ttk.Button(controls, text="Quit", command=self.on_quit, width=7).pack(side=tk.RIGHT, padx=2)

        if not self.graspnet_ready:
            self.grasp_btn.config(state=tk.DISABLED)

        self.status_var = tk.StringVar(value=f"Ready - Freeze -> Segment -> Grasp -> View 3D | {self.graspnet_status}")
        ttk.Label(main_frame, textvariable=self.status_var, relief=tk.SUNKEN, anchor=tk.W).pack(side=tk.BOTTOM, fill=tk.X, pady=(5, 0))
        self.root.bind("<Key>", self._on_key_global)

    def _on_key_global(self, event):
        focused = self.root.focus_get()
        in_text_entry = focused == self.text_entry
        key = event.keysym
        char = event.char
        if key == "Escape":
            if in_text_entry:
                self.root.focus_set()
            else:
                self.on_quit()
            return "break"
        if in_text_entry:
            return
        if key == "space":
            self.on_freeze()
            return "break"
        if key == "Return":
            self.on_segment()
            return "break"
        if char in ("g", "G"):
            self.on_grasp()
            return "break"
        if char in ("r", "R"):
            self.on_reset()
            return "break"
        if char in ("d", "D"):
            self.toggle_depth()
            return "break"
        if char in ("v", "V"):
            self.on_view3d()
            return "break"

    def update_frame(self):
        if not self.running:
            return
        try:
            if not self.frozen:
                ok, color, depth_raw, depth_meters = self.camera.get_frames()
                if not ok:
                    self.root.after(50, self.update_frame)
                    return
                self.current_color = color
                self.current_depth_raw = depth_raw
                self.current_depth_meters = depth_meters
                frame = color.copy()
            else:
                frame = self.frozen_color.copy()
                if self.result is not None:
                    frame = apply_masks_overlay(frame, self.result["masks"], self.result["scores"], self.result["boxes"])

            if self.show_depth:
                depth_vis = depth_to_colormap((self.frozen_depth_meters * 1000).astype(np.uint16) if self.frozen else self.current_depth_raw)
                depth_vis = cv2.resize(depth_vis, (frame.shape[1], frame.shape[0]))
                frame = np.hstack([frame, depth_vis])

            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            pil_img = Image.fromarray(frame_rgb)
            target_w = self.display_w * (2 if self.show_depth else 1)
            pil_img = pil_img.resize((target_w, self.display_h), Image.LANCZOS)
            self.canvas.config(width=target_w, height=self.display_h)
            self.photo = ImageTk.PhotoImage(image=pil_img)
            self.canvas.create_image(0, 0, anchor=tk.NW, image=self.photo)
        except Exception as exc:
            self.status_var.set(f"Camera read failed: {str(exc)[:120]}")

        self.root.after(33, self.update_frame)

    def on_freeze(self):
        if not hasattr(self, "current_color"):
            self.status_var.set("Waiting for camera frames...")
            return
        self.frozen = not self.frozen
        if self.frozen:
            self.frozen_color = self.current_color.copy()
            self.frozen_depth_raw = self.current_depth_raw.copy()
            self.frozen_depth_meters = self.current_depth_meters.copy()
            self.result = None
            self.pointclouds = []
            self.grasp_groups = []
            self.freeze_btn.config(text="Unfreeze")
            self.status_var.set("Frame frozen - Enter a prompt and click Segment")
            self.text_entry.focus_set()
        else:
            self.result = None
            self.pointclouds = []
            self.grasp_groups = []
            self.freeze_btn.config(text="Freeze")
            self.status_var.set(f"Live preview | {self.graspnet_status}")
            self.root.focus_set()

    def on_segment(self):
        if not self.frozen:
            self.status_var.set("Please freeze a frame first")
            return
        text = self.text_var.get().strip()
        if not text:
            self.status_var.set("Please enter a text prompt")
            return
        if self.processing:
            return
        self.processing = True
        self.grasp_groups = []
        self.status_var.set(f'Segmenting "{text}"...')
        self.seg_btn.config(state=tk.DISABLED)
        self.root.focus_set()
        threading.Thread(target=self._do_segment, args=(text,), daemon=True).start()

    def _do_segment(self, text):
        try:
            t0 = time.time()
            self.result = self.segmenter.segment_text(self.frozen_color, text)
            masks = self.result["masks"]
            count = masks.shape[0] if hasattr(masks, "shape") and len(masks.shape) >= 3 else len(masks)
            if count == 0:
                self.result = None
                self.pointclouds = []
                self.root.after(0, lambda: self.status_var.set(f'No object found for "{text}"'))
                return
            self.pointclouds = save_segmentation_outputs(
                color_bgr=self.frozen_color,
                depth_meters=self.frozen_depth_meters,
                masks=self.result["masks"],
                scores=self.result["scores"],
                boxes=self.result["boxes"],
                text_prompt=text,
                intrinsics=self.camera.intrinsics,
                clip_max=self.clip_max,
                output_dir=self.output_dir,
            )
            total = time.time() - t0
            num_points = sum(len(p.points) for p in self.pointclouds if p is not None)
            message = f'Done: "{text}" | {count} instance(s) | {num_points} 3D points | {total:.1f}s'
            if self.graspnet_ready:
                message += " | Click Grasp"
            self.root.after(0, lambda: self.status_var.set(message))
        except Exception as exc:
            self.root.after(0, lambda: self.status_var.set(f"Error: {str(exc)[:120]}"))
        finally:
            self.processing = False
            self.root.after(0, lambda: self.seg_btn.config(state=tk.NORMAL))

    def on_grasp(self):
        if not self.graspnet_ready:
            self.status_var.set(self.graspnet_status)
            return
        if self.result is None:
            self.status_var.set("Please run segmentation first")
            return
        if self.grasp_processing:
            return
        self.grasp_processing = True
        self.grasp_btn.config(state=tk.DISABLED)
        self.status_var.set("Running GraspNet...")
        self.root.focus_set()
        threading.Thread(target=self._do_grasp, args=(self.text_var.get().strip(),), daemon=True).start()

    def _do_grasp(self, text):
        try:
            masks = self.result["masks"]
            count = masks.shape[0] if hasattr(masks, "shape") and len(masks.shape) >= 3 else len(masks)
            scene_points = depth_to_scene_points(self.frozen_depth_meters, self.camera.intrinsics, clip_max=self.clip_max, mask=None)
            grasp_groups = []
            t0 = time.time()
            for index in range(count):
                mask = masks[index].squeeze()
                mask_np = mask.detach().cpu().numpy().astype(bool) if isinstance(mask, torch.Tensor) else np.asarray(mask).astype(bool)
                object_points = depth_to_scene_points(self.frozen_depth_meters, self.camera.intrinsics, clip_max=self.clip_max, mask=mask_np)
                if object_points is None or len(object_points) < 32:
                    grasp_groups.append(None)
                    continue
                grasp_groups.append(self.graspnet.predict(scene_points=scene_points, object_points=object_points))
            self.grasp_groups = grasp_groups
            save_grasp_results(grasp_groups, text_prompt=text, output_dir=self.output_dir)
            total_grasps = sum(len(g) for g in grasp_groups if g is not None)
            elapsed = time.time() - t0
            self.root.after(0, lambda: self.status_var.set(f'Grasp done: "{text}" | total {total_grasps} grasp(s) | {elapsed:.1f}s | View 3D' if total_grasps > 0 else "No valid grasp found"))
        except Exception as exc:
            self.root.after(0, lambda: self.status_var.set(f"Grasp error: {str(exc)[:120]}"))
        finally:
            self.grasp_processing = False
            self.root.after(0, lambda: self.grasp_btn.config(state=(tk.NORMAL if self.graspnet_ready else tk.DISABLED)))

    def on_view3d(self):
        if not [pcd for pcd in self.pointclouds if pcd is not None]:
            self.status_var.set("No point cloud to display - run segmentation first")
            return
        self.status_var.set("Opening 3D viewer...")
        threading.Thread(target=visualize_3d, args=(self.pointclouds, self.text_var.get().strip(), self.grasp_groups, 10), daemon=True).start()

    def toggle_depth(self):
        self.show_depth = not self.show_depth
        self.status_var.set(f"Display mode: {'RGB + Depth' if self.show_depth else 'RGB'}")

    def on_reset(self):
        self.result = None
        self.pointclouds = []
        self.grasp_groups = []
        self.text_var.set("")
        self.status_var.set(f"Reset done | {self.graspnet_status}")
        self.root.focus_set()

    def on_quit(self):
        self.running = False
        try:
            if self.camera is not None:
                self.camera.release()
        finally:
            self.root.destroy()

    def run(self):
        self.current_color = np.zeros((self.display_h, self.display_w, 3), dtype=np.uint8)
        self.current_depth_raw = np.zeros((self.display_h, self.display_w), dtype=np.uint16)
        self.current_depth_meters = np.zeros((self.display_h, self.display_w), dtype=np.float32)
        self.update_frame()
        self.root.mainloop()
