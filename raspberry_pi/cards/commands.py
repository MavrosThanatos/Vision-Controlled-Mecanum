"""Which colour means which command.

Its own module, with no imports, because it is policy rather than detection
and three layers need it: the detector labels a blob, the filter votes on
labels, and the mapper turns a label into velocity. Keeping it in detect.py
meant the filter could not be imported without OpenCV.

Hue assignment is a safety decision. Misdetection is not symmetric: a red
jumper read as STOP is fail-safe, a green one read as "translate forward" is
not. The fail-dangerous commands sit on the hues least likely to occur by
accident indoors, and STOP on the one most likely to.

GREEN carries TRANSLATE against that rule, by an explicit operator decision,
for legibility. Swapping GREEN and VIOLET back is a two-line change here plus
a recalibration, and is the first remedy to try if a false TRANSLATE is seen.
"""

CARD_COMMANDS = {
    "STOP": "stop",            # red     - accidental reds fail toward stopping
    "ARM": "arm",              # yellow  - highest luma, best in poor light
    "TRANSLATE": "translate",  # green   - operator's choice; see above
    "DISARM": "disarm",        # violet  - rare indoors, and a misread only stops
    "ROTATE": "rotate",        # blue    - rare indoors, fail-dangerous
}
