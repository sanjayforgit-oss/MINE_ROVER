import urllib.request
import re
import os

url = 'https://science.nasa.gov/resource/curiosity-rover-3d-model/'
req = urllib.request.Request(url, headers={'User-Agent': 'Mozilla/5.0'})
try:
    with urllib.request.urlopen(req) as resp:
        html = resp.read().decode('utf-8', errors='ignore')
        images = [m for m in re.findall(r'https?://[^\s"\'<>]+\.(?:png|jpg|jpeg)', html) if 'rover' in m.lower() or 'curiosity' in m.lower()]
        models = re.findall(r'https?://[^\s"\'<>]+\.(?:glb|gltf|zip|usdz)', html)
        print('Matching images:', images[:5])
        print('Matching models:', models[:5])
        
        # Download first relevant image
        if images:
            img_url = images[0]
            print('Downloading image:', img_url)
            req_img = urllib.request.Request(img_url, headers={'User-Agent': 'Mozilla/5.0'})
            with urllib.request.urlopen(req_img) as img_resp, open('assets/rover/candidates/nasa_curiosity_3d.jpg', 'wb') as f:
                f.write(img_resp.read())
            print('Saved to assets/rover/candidates/nasa_curiosity_3d.jpg')
except Exception as e:
    print('Error:', e)
