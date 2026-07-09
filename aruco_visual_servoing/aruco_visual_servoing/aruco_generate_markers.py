import cv2
import os

# Create a directory for textures if it doesn't exist
texture_path = "../models/textures"
os.makedirs(texture_path, exist_ok=True)

# Define dictionary (DICT_4X4_50 matches our updated detector configuration)
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

for i in range(5):
    # Modern OpenCV 4.x marker generation function replacement
    img = cv2.aruco.generateImageMarker(dictionary, i, 200) 
    
    filename = f"{texture_path}/marker_{i}.png"
    cv2.imwrite(filename, img)
    print(f"Generated modern image token at: {filename}")
