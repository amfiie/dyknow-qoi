import cv2 as cv
import numpy as np
import os
from collections import deque

path = os.getcwd() + "/data/"

# 1. Load template and compute features ONCE
train_img_bgr = cv.imread(path + "ArUco.jpg")
train_img_gray = cv.cvtColor(train_img_bgr, cv.COLOR_BGR2GRAY)

sift = cv.SIFT_create()
kp1, des1 = sift.detectAndCompute(train_img_gray, None)
bf = cv.BFMatcher()

cap = cv.VideoCapture(path + "ArUco.mp4")

# Set up the live toggle state
# 1: Baseline, 2: CLAHE, 3: Gaussian, 4: Bilateral
current_filter_mode = 1 
filter_names = {
    1: "Baseline (Gray)",
    2: "CLAHE (Contrast Boost)",
    3: "Gaussian Blur",
    4: "Bilateral (Edge Preserving)"
}

# Store the last 10 frames of data
history_length = 10
ratio_history = deque(maxlen=history_length)
inlier_history = deque(maxlen=history_length)

while True:
    ret, frame = cap.read()
    if not ret:
        # Loop video if it ends (optional, good for testing)
        cap.set(cv.CAP_PROP_POS_FRAMES, 0)
        continue

    # Crop the frame
    test_img_bgr = frame[500:1500, 0:1000]
    test_img_gray = cv.cvtColor(test_img_bgr, cv.COLOR_BGR2GRAY)

    # Apply the currently selected filter
    if current_filter_mode == 1:
        processed_img = test_img_gray
    elif current_filter_mode == 2:
        clahe = cv.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
        processed_img = clahe.apply(test_img_gray)
    elif current_filter_mode == 3:
        processed_img = cv.GaussianBlur(test_img_gray, (5, 5), 0)
    elif current_filter_mode == 4:
        processed_img = cv.bilateralFilter(test_img_gray, 9, 75, 75)

    # Detect features on the FILTERED image
    kp2, des2 = sift.detectAndCompute(processed_img, None)
    
    if des2 is None or len(des2) < 2:
        cv.imshow("Live SIFT Matches", test_img_bgr)
        key = cv.waitKey(1) & 0xFF
        if key == ord('q'): break
        continue

    # Match descriptors
    matches = bf.knnMatch(des1, des2, k=2)
    good_matches = [m for m, n in matches if m.distance < 0.75 * n.distance]

    inlier_count = 0
    inlier_ratio = 0.0
    
    # RANSAC and Homography
    if len(good_matches) > 4:
        src_pts = np.float32([kp1[m.queryIdx].pt for m in good_matches]).reshape(-1, 1, 2)
        dst_pts = np.float32([kp2[m.trainIdx].pt for m in good_matches]).reshape(-1, 1, 2)
        
        M, mask = cv.findHomography(src_pts, dst_pts, cv.RANSAC, 5.0)
        
        if mask is not None:
            inlier_count = int(np.sum(mask))
            inlier_ratio = inlier_count / len(good_matches)

            # --- NEW: Add to history ---
            ratio_history.append(inlier_ratio)
            inlier_history.append(inlier_count)
            
            # Draw Green Bounding Box if match is solid
            if inlier_count > 10: 
                h, w = train_img_gray.shape
                pts = np.float32([[0,0], [0,h-1], [w-1,h-1], [w-1,0]]).reshape(-1,1,2)
                dst = cv.perspectiveTransform(pts, M)
                test_img_bgr = cv.polylines(test_img_bgr, [np.int32(dst)], True, (0,255,0), 3, cv.LINE_AA)

    # Format and draw matches
    draw_matches = [[m] for m in good_matches[:50]]
    img_matches = cv.drawMatchesKnn(train_img_bgr, kp1, test_img_bgr, kp2, draw_matches, None, flags=2)

    # --- NEW: Calculate Averages ---
    # Default to 0 if history is empty to prevent errors
    avg_ratio = sum(ratio_history) / len(ratio_history) if ratio_history else 0.0
    avg_inliers = int(sum(inlier_history) / len(inlier_history)) if inlier_history else 0

    # --- UI OVERLAY ---
    cv.rectangle(img_matches, (10, 10), (500, 180), (0, 0, 0), -1)
    cv.putText(img_matches, f"Filter: {filter_names[current_filter_mode]}", (20, 45), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    cv.putText(img_matches, f"Good Matches (Raw): {len(good_matches)}", (20, 85), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    
    # Display the SMOOTHED metrics
    cv.putText(img_matches, f"Avg Inliers: {avg_inliers}", (20, 125), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv.putText(img_matches, f"Avg Ratio: {avg_ratio:.1%}", (20, 165), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

    # Instructions
    cv.putText(img_matches, "Press 1,2,3,4 to change filter. 'q' to quit.", (20, img_matches.shape[0] - 30), cv.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    cv.imshow("Live SIFT Matches", img_matches)

    # --- KEYBOARD CONTROLS ---
    key = cv.waitKey(1) & 0xFF
    if key == ord('q'):
        break
    elif key == ord('1'):
        current_filter_mode = 1
    elif key == ord('2'):
        current_filter_mode = 2
    elif key == ord('3'):
        current_filter_mode = 3
    elif key == ord('4'):
        current_filter_mode = 4

cap.release()
cv.destroyAllWindows()