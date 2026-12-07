import cv2
import numpy as np


class ColorShapeDetector:
    def __init__(
        self,
        # ---- Object Type ----
        target_type="auto",  # "auto", "cube", "cylinder", "cap"
        # ---- Color (yellow) ----
        lower_hsv=(20, 90, 90),          
        upper_hsv=(40,255,255),
        lab_b_min=155,
        ###### For ambienti piu scuri come in ESA Lab ######
        # lower_hsv=(35, 40, 20),
        # upper_hsv=(75,255,255),
        # lab_b_min=100,  
        # ---- Morphology ----
        erode_iter=1,
        dilate_iter=2,
        # ---- Geometric Filters ----
        min_area=800,                    # pixel^2
        max_area_ratio=0.35,             # max area = 35% of the image
        min_solidity=0.85,
        min_circularity=0.58,            # 4πA/P^2
        max_aspect_ratio=1.8,            # discard overly elongated contours
        # ---- Hough (optional verification of the “cap”) ----
        use_hough=True,
        hough_dp=1.2, hough_min_dist=20,
        hough_param1=120, hough_param2=18,
        hough_min_radius=6, hough_max_radius=90
    ):
        self.target_type = target_type

        self.lower_hsv = np.array(lower_hsv, np.uint8)
        self.upper_hsv = np.array(upper_hsv, np.uint8)
        self.lab_b_min = int(lab_b_min)

        self.erode_iter = int(erode_iter)
        self.dilate_iter = int(dilate_iter)

        self.min_area = int(min_area)
        self.max_area_ratio = float(max_area_ratio)
        self.min_solidity = float(min_solidity)
        self.min_circularity = float(min_circularity)
        self.max_aspect_ratio = float(max_aspect_ratio)

        self.use_hough = bool(use_hough)
        self.hough_dp = float(hough_dp)
        self.hough_min_dist = int(hough_min_dist)
        self.hough_param1 = int(hough_param1)
        self.hough_param2 = int(hough_param2)
        self.hough_min_radius = int(hough_min_radius)
        self.hough_max_radius = int(hough_max_radius)

    # ---------------- Core ----------------
    def detect(self, bgr, debug_name=None):
        H, W = bgr.shape[:2]
        max_area = self.max_area_ratio * (H * W)

        # Color Mask: HSV ∩ LAB(b)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        ##### For darker environments like in Lab, add #####
        # hsv[:,:,2] = cv2.equalizeHist(hsv[:,:,2])

        mask_hsv = cv2.inRange(hsv, self.lower_hsv, self.upper_hsv)

        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        b_chan = lab[:, :, 2]
        mask_lab = cv2.inRange(b_chan, self.lab_b_min, 255) # type: ignore

        mask = cv2.bitwise_and(mask_hsv, mask_lab)
        ##### For darker environments like in Lab, add #####
        # mask = cv2.GaussianBlur(mask, (5, 5), 0)

        if self.erode_iter > 0:
            mask = cv2.erode(mask, None, iterations=self.erode_iter) # type: ignore
        if self.dilate_iter > 0:
            mask = cv2.dilate(mask, None, iterations=self.dilate_iter) # type: ignore

        # Contours and Geometric Filters
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in cnts:
            area = cv2.contourArea(c)
            if area < self.min_area or area > max_area:
                continue

            x, y, w, h = cv2.boundingRect(c)
            if w <= 0 or h <= 0:
                continue
            
            peri = cv2.arcLength(c, True)
            if peri <= 1e-6:
                continue

            circularity = 4.0 * np.pi * (area / (peri * peri))
            if circularity < self.min_circularity:
                continue

            hull = cv2.convexHull(c)
            hull_area = cv2.contourArea(hull)
            if hull_area <= 1e-6:
                continue
            solidity = float(area) / float(hull_area)
            if solidity < self.min_solidity:
                continue

            ar = max(w, h) / float(min(w, h))
            if ar > self.max_aspect_ratio:
                continue

            # Verify shape (Hough) — only if requested and for plausible candidates
            hough_ok = True
            if self.use_hough and self.target_type == "auto":
                pad = int(max(2, 0.08 * max(w, h)))
                x1 = max(0, x - pad); y1 = max(0, y - pad)
                x2 = min(W, x + w + pad); y2 = min(H, y + h + pad)
                crop = bgr[y1:y2, x1:x2]
                gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
                gray = cv2.medianBlur(gray, 5)
                circles = cv2.HoughCircles(
                    gray, cv2.HOUGH_GRADIENT, dp=self.hough_dp, minDist=self.hough_min_dist,
                    param1=self.hough_param1, param2=self.hough_param2,
                    minRadius=self.hough_min_radius, maxRadius=self.hough_max_radius
                )
                hough_ok = circles is not None

            if not hough_ok:
                continue

            # --- Classification of shape based on expected type ---
            shape_type = "unknown"
            if self.target_type == "cube":
                approx = cv2.approxPolyDP(c, 0.04 * peri, True)
                if len(approx) == 4:
                    if ar <= 1.8:  # accepts also not too elongated rectangles
                        shape_type = "cube"
            elif self.target_type == "cylinder":
                shape_type = "cylinder"  # rectangle → already filtered by aspect_ratio
            elif self.target_type == "cone":
                approx = cv2.approxPolyDP(c, 0.04 * peri, True)
                if 4 <= len(approx) <= 6:  # trapezoidal shapes
                    shape_type = "cone"

            # --- Save result ---
            score = float(area) * float(circularity)
            out.append({
                "bbox": (int(x), int(y), int(w), int(h)),
                "score": score,
                "circularity": float(circularity),
                "solidity": float(solidity),
                "type": shape_type,
            })

        # If nothing passes, I make a slightly more permissive fallback
        if not out:
            lower2 = np.array((12, 70, 70), np.uint8)
            upper2 = np.array((40,255,255), np.uint8)
            ##### For darker environments like in Lab #####
            # lower2 = np.array((30, 30, 30), np.uint8)
            # upper2 = np.array((85,255,255), np.uint8)
            mask2 = cv2.inRange(hsv, lower2, upper2)
            mask2 = cv2.bitwise_and(mask2, mask_lab)
            mask2 = cv2.dilate(cv2.erode(mask2, None, 1), None, 2) # type: ignore
            cnts2, _ = cv2.findContours(mask2, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts2:
                area = cv2.contourArea(c)
                if area < self.min_area or area > max_area:
                    continue
                x,y,w,h = cv2.boundingRect(c)
                peri = cv2.arcLength(c, True)
                circularity = 4.0 * np.pi * (area / (peri * peri)) if peri > 0 else 0
                if circularity < (self.min_circularity - 0.05):  # allowed but not too much
                    continue
                out.append({
                    "bbox": (int(x), int(y), int(w), int(h)),
                    "score": float(area) * float(circularity),
                    "circularity": float(circularity),
                    "solidity": 1.0,
                })

        out.sort(key=lambda d: d["score"], reverse=True)

        if debug_name:
            print(f"[COLOR/SHAPE] Found {len(out)} objects")

        return out


def get_detector():
    return ColorShapeDetector(
        lower_hsv=(16, 90, 90),
        upper_hsv=(36,255,255),
        lab_b_min=155,
        erode_iter=1,
        dilate_iter=2,
        min_area=800,
        max_area_ratio=0.35,
        min_solidity=0.85,
        min_circularity=0.58,
        max_aspect_ratio=1.8,
        use_hough=True,
        hough_dp=1.2, hough_min_dist=20,
        hough_param1=120, hough_param2=18,
        hough_min_radius=6, hough_max_radius=90
    )