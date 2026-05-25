from __future__ import annotations

import cv2
from PIL import Image
import torch

from sam3.model_builder import build_sam3_image_model
from sam3.model.sam3_image_processor import Sam3Processor

from .model_paths import resolve_sam3_checkpoint_path


class SAM3Segmenter:
    """Thin SAM3 wrapper for text-driven segmentation on RGB images."""

    def __init__(self, device: str = "cuda", checkpoint_path: str = ""):
        if not torch.cuda.is_available() and device == "cuda":
            device = "cpu"
        if device == "cuda":
            torch.backends.cuda.matmul.allow_tf32 = True
            torch.backends.cudnn.allow_tf32 = True
        self.device = device
        resolved_checkpoint = resolve_sam3_checkpoint_path(checkpoint_path)
        model = build_sam3_image_model(
            device=device,
            eval_mode=True,
            checkpoint_path=resolved_checkpoint or None,
        )
        self.processor = Sam3Processor(model)

    def segment_text(self, color_bgr, text_prompt: str):
        image_rgb = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2RGB)
        pil_image = Image.fromarray(image_rgb)
        inference_state = self.processor.set_image(pil_image)
        return self.processor.set_text_prompt(state=inference_state, prompt=text_prompt)
