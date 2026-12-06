"""ByteTrack via supervision: the same tracker, with the same parameters, for every model, so the
tracker stage of the end-to-end timing is comparable across configs."""
from __future__ import annotations

import numpy as np


class ByteTracker:
    def __init__(self, score_thr: float = 0.25, frame_rate: int = 30):
        import supervision as sv
        self._sv = sv
        try:
            self.tracker = sv.ByteTrack(track_activation_threshold=score_thr,
                                        lost_track_buffer=30,
                                        minimum_matching_threshold=0.8,
                                        frame_rate=frame_rate)
        except TypeError:  # older supervision: fewer kwargs
            self.tracker = sv.ByteTrack()

    def update(self, dets: np.ndarray) -> int:
        """dets (N,6) xyxy,score,cls -> number of live tracks after the update."""
        sv = self._sv
        if len(dets) == 0:
            det = sv.Detections.empty()
        else:
            det = sv.Detections(xyxy=dets[:, :4].astype(np.float32),
                                confidence=dets[:, 4].astype(np.float32),
                                class_id=dets[:, 5].astype(int))
        try:
            out = self.tracker.update_with_detections(det)
        except AttributeError:  # very old supervision
            out = self.tracker.update_with_detections(detections=det)
        return 0 if out is None else len(out)
