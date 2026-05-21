import cv2
import numpy as np
import matplotlib.pyplot as plt


img = cv2.imread("/Users/markushandstedt/Projects/thesis/dyknow-qoi/dyknow_qoi_experiment/data/tunnel.jpg")

gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
equ = cv2.equalizeHist(gray)
sha = cv2.bilateralFilter(gray, 9, 75, 75)
equ_sha = cv2.bilateralFilter(equ, 9, 75, 75)
sha_equ = cv2.equalizeHist(sha)

def detect_edges(image):
  edges = cv2.Canny(image, 50, 150)

  kernel = np.ones((3,3), np.uint8)
  dilated = cv2.dilate(edges, kernel, iterations=1)

  # 4. Find and Filter Contours (Object Detection Logic)
  contours, _ = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

  # Create a blank mask to draw the "clean" car outline
  mask = np.zeros_like(edges)

  for cnt in contours:
      # Only keep large objects (ignore the grass/noise)
      if cv2.contourArea(cnt) > 500: 
          cv2.drawContours(mask, [cnt], -1, 255, -1) # Fill the car shape

  # 5. Inversion (If you want black edges on white)
  # inverted_edges = cv2.bitwise_not(edges)

  return edges


row1 = np.hstack((gray, equ, sha))
row2 = np.hstack((detect_edges(gray), detect_edges(equ), detect_edges(sha)))
res = np.vstack((row1, row2))

def get_edge_density(edge_map):
    # Count non-zero pixels (the white ones)
    edge_pixels = np.count_nonzero(edge_map)
    
    # Total number of pixels in the image
    total_pixels = edge_map.size
    
    # Calculate density as a percentage
    density = (edge_pixels / total_pixels) * 100
    return density

densities = [get_edge_density(detect_edges(img)) for img in [gray, equ, sha, equ_sha, sha_equ]]

# Print them out to compare
for name, d in zip(["Gray", "Equalized", "Filtered", "Equalized+Filtered", "Filtered+Equalized"], densities):
    print(f"{name} Density: {d:.4f}%")

plt.figure(figsize=(10, 5))
plt.imshow(res, cmap='gray')  
plt.title("Original vs Equalized Image")
plt.axis('off')  
plt.show()
