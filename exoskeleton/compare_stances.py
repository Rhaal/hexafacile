"""Print centered all-contact and worst single-foot-swing margins."""

import numpy as np

from .geometry import static_margin


def main():
    half_length = 0.45
    print("stance    width (m)    all feet (m)    worst swing (m)")
    for name, half_width in (("narrow", 0.15), ("wide", 0.45)):
        contacts = np.array([(x, y) for x in (half_length, 0, -half_length)
                             for y in (half_width, -half_width)])
        swing = min(static_margin(np.delete(contacts, i, axis=0), (0, 0))
                    for i in range(len(contacts)))
        print(f"{name:6}    {2 * half_width:9.3f}    "
              f"{static_margin(contacts, (0, 0)):12.3f}    {swing:15.3f}")


if __name__ == "__main__":
    main()
