# Copyright (c) 2017-2025 Anton Matosov
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

import matplotlib.pyplot as plt
import numpy as np


def add_inline_labels(axes: plt.Axes, fontsize: str = 'medium') -> None:
    """Write the label of each labelled straight line at its midpoint, along the line."""
    for line in axes.get_lines():
        label = str(line.get_label())
        if label.startswith('_'):  # Matplotlib's marker for lines without a label
            continue

        points = np.column_stack(line.get_data()).astype(float)
        start, end = points[0], points[-1]
        dx, dy = end - start
        angle = np.degrees(np.arctan2(dy, dx))
        # Keep the text upright whichever way the line is drawn
        angle = (angle + 90) % 180 - 90

        axes.text(
            *(start + end) / 2,
            label,
            color=line.get_color(),
            fontsize=fontsize,
            ha='center',
            va='center',
            rotation=angle,
            rotation_mode='anchor',
            transform_rotates_text=True,
            bbox={'facecolor': axes.get_facecolor(), 'edgecolor': 'none', 'pad': 2},
        )
