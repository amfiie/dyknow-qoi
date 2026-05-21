import cv2
import numpy as np
import matplotlib.pyplot as plt
import time
import sys


def load_reference_image(path):
    """Load the reference image for ArUco marker detection."""
    img = cv2.imread(path)
    if img is None:
        raise FileNotFoundError(f"Image not found at {path}")
    
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    _, binary = cv2.threshold(gray, 100, 255, cv2.THRESH_BINARY_INV)

    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    largest_contour = max(contours, key=cv2.contourArea)

    epsilon = 0.05 * cv2.arcLength(largest_contour, True)
    reference_shape = cv2.approxPolyDP(largest_contour, epsilon, True)

    return reference_shape

def calculate_fidelity(contour):
    if contour is None or len(contour) == 0:
        return 0.0
    
    error = cv2.matchShapes(contour, REFERENCE_SHAPE, cv2.CONTOURS_MATCH_I2, 0.0)

    fidelity = max(0.0, 1.0 - (error * 2.0))
    return fidelity

def extract_target_contour(binary_mask):
    """Helper to find the largest contour that looks roughly like a polygon."""
    contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    
    # Sort by area and grab the biggest one
    largest_contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest_contour) < 500: # Ignore tiny specks of noise
        return None
        
    epsilon = 0.05 * cv2.arcLength(largest_contour, True)
    approx = cv2.approxPolyDP(largest_contour, epsilon, True)
    return approx

def level_0_fast(gray):
    """Fastest: Basic threshold. Fails in shadows."""
    _, binary = cv2.threshold(gray, 100, 255, cv2.THRESH_BINARY_INV)
    return extract_target_contour(binary)

def level_1_adaptive(gray):
    """Medium: Handles shadows using local neighborhood adaptive thresholding."""
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    binary = cv2.adaptiveThreshold(blurred, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, 
                                   cv2.THRESH_BINARY_INV, 11, 2)
    return extract_target_contour(binary)

def level_2_heavy(gray):
    """Heavy: Fixes shadows and motion blur."""
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
    enhanced = clahe.apply(gray)
    filtered = cv2.bilateralFilter(enhanced, 9, 75, 75)
    binary = cv2.adaptiveThreshold(filtered, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, 
                                   cv2.THRESH_BINARY_INV, 11, 2)
    return extract_target_contour(binary)

# ==========================================
# 4. THE ADAPTIVE PLANNER 
# ==========================================
def run_experiment(video_source=0):
    cap = cv2.VideoCapture(video_source)
    
    current_level = 0
    stable_frames = 0
    
    # Planner Thresholds
    QUALITY_MIN = 0.80  # Drop below this? Upgrade pipeline.
    QUALITY_MAX = 0.95  # Above this for a while? Downgrade pipeline.
    
    while True:
        ret, frame = cap.read()
        if not ret:
            break
            
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Track Compute Time
        start_time = time.perf_counter()
        
        current_level = 2

        # Apply the current configuration
        if current_level == 0:
            target = level_0_fast(gray)
        elif current_level == 1:
            target = level_1_adaptive(gray)
        else:
            target = level_2_heavy(gray)
            
        compute_time_ms = (time.perf_counter() - start_time) * 1000
        
        # Measure Quality
        fidelity = calculate_fidelity(target)
        
        # --- THE PLANNER LOGIC ---
        if fidelity < QUALITY_MIN:
            current_level = min(2, current_level + 1)
            stable_frames = 0
        elif fidelity > QUALITY_MAX:
            stable_frames += 1
            if stable_frames > 15: 
                current_level = max(0, current_level - 1)
                stable_frames = 0
        else:
            stable_frames = 0

        # --- VISUALIZATION ---
        display_frame = frame.copy()
        
        if target is not None and fidelity > 0.4:
            cv2.drawContours(display_frame, [target], -1, (0, 255, 0), 3)
            
        color = (0, 255, 0) if fidelity >= QUALITY_MIN else (0, 0, 255)
        cv2.putText(display_frame, f"PLANNER LEVEL: {current_level}", (20, 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 0), 2)
        cv2.putText(display_frame, f"QUALITY (Fidelity): {fidelity:.2f}", (20, 80), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        cv2.putText(display_frame, f"COMPUTE COST: {compute_time_ms:.1f} ms", (20, 120), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        
        cv2.imshow("Quality-Aware Adaptive Planner", display_frame)
        
        if cv2.waitKey(30) & 0xFF == ord('q'):
            break
            
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    PATH = "/Users/markushandstedt/Projects/thesis/dyknow-qoi/dyknow_qoi_experiment/data/"
    REFERENCE_SHAPE = load_reference_image(PATH + "ArUco.jpg")

    run_experiment(video_source=PATH + "ArUco.mp4")  # Change to video file path if needed
