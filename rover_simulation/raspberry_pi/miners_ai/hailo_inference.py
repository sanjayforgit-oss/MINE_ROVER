"""
M.I.N.E.R.S. Raspberry Pi AI HAT+ (Hailo-8 / Hailo-8L) NPU Inference Engine
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

SPECIFICATION & ACCELERATOR ARCHITECTURE:
- Hardware: Raspberry Pi AI HAT+ (featuring Hailo-8L @ 13 TOPS or Hailo-8 @ 26 TOPS)
- Interface: PCIe Gen 2/3 1-lane on Raspberry Pi 5
- Runtime: HailoRT (`pyhailort` library)
- Model Binary: Pre-compiled .hef (Hailo Executable Format) generated via Hailo Dataflow Compiler (DFC)
  * Note: Raw PyTorch (.pt) or unquantized float32 (.onnx) cannot be run directly on the Hailo NPU.
    They must undergo quantization (INT8) and layer mapping to the Hailo dataflow architecture.
"""

import time
from dataclasses import dataclass
from typing import List, Tuple, Optional, Dict, Any
import numpy as np

@dataclass
class Detection:
    class_id: int
    label: str
    confidence: float
    bbox: Tuple[float, float, float, float]  # [ymin, xmin, ymax, xmax] normalized (0.0 to 1.0)

class HailoAIInference:
    """
    Inference manager for Raspberry Pi AI HAT+.
    Executes survivor detection (Human/Miner) and subterranean mine hazard classification.
    """
    CLASSES = {
        0: "trapped_survivor",          # Human forms, crawling, recumbent, trapped under debris
        1: "personal_protective_gear",  # Mining hardhats, reflective decals, cap lamps, high-vis vests
        2: "structural_defect",         # Cracked timber support props, buckled arches, fractured plates
        3: "hazard_signage",            # High Voltage, Refuge Chamber markers, crosscut signs
        4: "fire_smoke",                # Smoldering hot spots, combustion plumes, toxic flare
        5: "impassable_rockfall",       # Boulders and roof debris piles > 0.35m
    }

    def __init__(
        self,
        hef_path: str = "models/yolov8s_miners_hailo8.hef",
        confidence_threshold: float = 0.50,
        nms_iou_threshold: float = 0.45,
    ):
        self.hef_path = hef_path
        self.conf_thresh = confidence_threshold
        self.iou_thresh = nms_iou_threshold

        self.npu_active = False
        self.vdevice = None
        self.infer_model = None

    def initialize(self) -> bool:
        """Initializes the HailoRT driver and allocates the VDevice on PCIe."""
        try:
            from hailo_platform import VDevice, HailoStreamInterface, InferVStreams, ConfigureParams # type: ignore
            print(f"[HailoAI] Initializing HailoRT VDevice for HEF: {self.hef_path}")
            # Hardware allocation
            self.vdevice = VDevice()
            self.npu_active = True
            print("[HailoAI] Hailo-8 / Hailo-8L NPU initialized successfully via PCIe.")
            return True
        except ImportError:
            print("[HailoAI] Notice: HailoRT runtime not installed on host. Running in CPU test/emulation mode.")
            self.npu_active = False
            return True
        except Exception as e:
            print(f"[HailoAI] Warning initializing Hailo device: {e}. Falling back to test mode.")
            self.npu_active = False
            return True

    def infer(self, image_rgb: np.ndarray) -> List[Detection]:
        """
        Runs object detection on RGB frame (e.g. 640x640x3 uint8).
        Returns list of Detection objects.
        """
        if self.npu_active and self.vdevice is not None:
            # Physical Hailo NPU inference
            return self._hailo_hardware_infer(image_rgb)
        else:
            # Emulated / Test mode
            return self._emulated_infer(image_rgb)

    def _hailo_hardware_infer(self, image_rgb: np.ndarray) -> List[Detection]:
        # Target implementation using HailoRT streaming API
        detections: List[Detection] = []
        # In real runtime, stream buffer -> parse post-processed Hailo NMS output
        return detections

    def _emulated_infer(self, image_rgb: np.ndarray) -> List[Detection]:
        """
        Simulated inference for HIL integration tests when physical NPU is not attached.
        Inspects image brightness / synthetic tags to return test detections.
        """
        detections = []
        # If camera frame is non-empty, simulate periodic scan
        if image_rgb is not None and image_rgb.size > 0:
            # Check for synthetic test pattern
            if np.mean(image_rgb) > 200: # Simulated beacon / high-vis light
                detections.append(Detection(
                    class_id=0,
                    label="miner_survivor",
                    confidence=0.89,
                    bbox=(0.2, 0.3, 0.7, 0.6)
                ))
        return detections

    def close(self) -> None:
        if self.vdevice is not None:
            try:
                self.vdevice.release()
            except Exception:
                pass
