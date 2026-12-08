"""Validated RGB red-obstacle segmentation in the native camera plane."""
import cv2
import numpy as np


def detect(rgb):
    hsv = cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    mask = (((hsv[:,:,0]<12)|(hsv[:,:,0]>170)) & (hsv[:,:,1]>105) & (hsv[:,:,2]>45)).astype("uint8")
    n,labels,stats,_ = cv2.connectedComponentsWithStats(mask)
    boxes = []
    clean = np.zeros_like(mask)
    for i in range(1,n):
        x,y,w,h,pixels = stats[i]
        if pixels>=6:
            boxes.append([int(v) for v in (x,y,w,h)])
            clean[labels==i]=1
    overlay = rgb.copy()
    for x,y,w,h in boxes:
        cv2.rectangle(overlay,(x,y),(x+w-1,y+h-1),(0,255,80),1)
    return boxes,overlay,clean
