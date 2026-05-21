import cv2
import numpy as np
import matplotlib.pyplot as plt


def calculate_edge_density(edges):
    """Helper function to calculate the percentage of edge pixels."""
    return (np.count_nonzero(edges) / edges.size) * 100

def level_0_clear_sky(img, canny_lower=50, canny_upper=150):
    """
    Level 0: Baseline fast processing for clear, well-lit environments.
    Pipeline: Grayscale -> Gaussian (5x5) -> Canny
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blurred, canny_lower, canny_upper)
    return edges

def level_1_clutter_suppressor(img, canny_lower=50, canny_upper=150):
    """
    Level 1: High-frequency noise removal (grass, gravel, leaves).
    Pipeline: Grayscale -> Median (7x7) -> Canny
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    # Median blur is excellent for 'salt and pepper' noise without destroying edges
    blurred = cv2.medianBlur(gray, 7) 
    edges = cv2.Canny(blurred, canny_lower, canny_upper)
    return edges

def level_2_shadow_piercer(img, canny_lower=50, canny_upper=150):
    """
    Level 2: Contrast enhancement for shadows, tunnels, or bad lighting.
    Pipeline: Grayscale -> CLAHE -> Gaussian (5x5) -> Canny
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    
    # Apply CLAHE (Contrast Limited Adaptive Histogram Equalization)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
    enhanced = clahe.apply(gray)
    
    # Smooth the enhanced image to prevent CLAHE noise from becoming edges
    blurred = cv2.GaussianBlur(enhanced, (5, 5), 0)
    edges = cv2.Canny(blurred, canny_lower, canny_upper)
    return edges

def level_3_structure_restorer(img, canny_lower=50, canny_upper=150, blur_sigma=75):
    """
    Level 3: Heavy processing for severe noise and broken edges.
    Pipeline: Grayscale -> CLAHE -> Bilateral -> Canny -> Morphology
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    
    # 1. Fix lighting
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
    enhanced = clahe.apply(gray)
    
    # 2. Edge-preserving blur (heavy compute)
    filtered = cv2.bilateralFilter(enhanced, 9, blur_sigma, blur_sigma)
    
    # 3. Find edges
    edges = cv2.Canny(filtered, canny_lower, canny_upper)
    
    # 4. Morphological Closing (Glue broken edges together)
    kernel = np.ones((3,3), np.uint8)
    closed_edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel, iterations=1)
    
    return closed_edges


if __name__ == "__main__":
    path = "/Users/markushandstedt/Projects/thesis/dyknow-qoi/dyknow_qoi_experiment/data/"
    img = cv2.imread(path + "car.jpg")

    conf0 = level_0_clear_sky(img)
    conf1 = level_1_clutter_suppressor(img)
    conf2 = level_2_shadow_piercer(img)
    conf3 = level_3_structure_restorer(img)

    confs = np.hstack((conf0, conf1, conf2, conf3))

    print("Edge Densities:")
    for i, conf in enumerate([conf0, conf1, conf2, conf3]):
        density = calculate_edge_density(conf)
        print(f"Level {i} Density: {density:.4f}%")

    plt.figure(figsize=(10, 5))
    plt.imshow(confs, cmap='gray')  
    plt.title("Original vs Equalized Image")
    plt.axis('off')  
    plt.show()
