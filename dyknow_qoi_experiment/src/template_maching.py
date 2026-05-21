import cv2 as cv
import numpy as np
import matplotlib.pyplot as plt
import os

def templateMatching():

  path = os.getcwd() + "/data/"
  
  img = cv.imread(path + "car.jpg")
  img = cv.cvtColor(img, cv.COLOR_BGR2RGB)

  logo = cv.imread(path + "yugoLogo.png")
  logo = cv.cvtColor(logo, cv.COLOR_BGR2RGB)

  methods = [cv.TM_CCOEFF, 
             cv.TM_CCOEFF_NORMED, 
             cv.TM_CCORR,
             cv.TM_CCORR_NORMED,
             cv.TM_SQDIFF,
             cv.TM_SQDIFF_NORMED]

  title = ['cv.TM_CCOEFF', 
           'cv.TM_CCOEFF_NORMED', 
           'cv.TM_CCORR',
           'cv.TM_CCORR_NORMED',
           'cv.TM_SQDIFF',
           'cv.TM_SQDIFF_NORMED']
  
  for i, method in enumerate(methods):
    img_copy = img.copy()
    res = cv.matchTemplate(img_copy, logo, method)
    min_val, max_val, min_loc, max_loc = cv.minMaxLoc(res)

    if method in [cv.TM_SQDIFF, cv.TM_SQDIFF_NORMED]:
      top_left = min_loc
    else:
      top_left = max_loc

    h, w, _ = logo.shape
    bottom_right = (top_left[0] + w, top_left[1] + h)

    cv.rectangle(img_copy, top_left, bottom_right, (255, 255, 255), 10)

    plt.subplot(2, 3, i+1)
    plt.imshow(img_copy)
    plt.title(title[i])
    plt.axis('off')
  
  plt.suptitle("Template Matching Results")
  plt.show()


if __name__ == "__main__":
  templateMatching()
