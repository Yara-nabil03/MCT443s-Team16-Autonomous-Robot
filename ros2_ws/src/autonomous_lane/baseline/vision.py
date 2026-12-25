"""Tape centers from a scanline; report error in equivalent 320-pixel units."""
from math import nan

def observe(img):
    w,h = img.width,img.height
    if img.encoding not in ('rgb8','bgr8') or w < 32 or h < 10 or img.step < w*3 or len(img.data)<h*img.step:
        return nan, False
    start=int(.85*h)*img.step
    row=img.data[start:start+3*w]
    dark=[max(row[3*x:3*x+3])<65 for x in range(w)]
    if sum(dark)>.45*w:
        return nan, False
    centers=[]
    a=None
    for x,on in enumerate(dark+[False]):
        if on and a is None:
            a=x
        if not on and a is not None:
            if 0<a and x<w and 1<=x-a<=.1*w:
                centers.append((a+x-1)/2)
            a=None
    mid=(w-1)/2
    pairs=[(a+b)/2-mid for a,b in zip(centers,centers[1:]) if a<mid<b and .15*w<b-a<.95*w]
    return (pairs[0]*320/w if pairs else nan), True
