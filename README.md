# Pool_lap_counter_imu
A lap counter using an IMU for the pool.

This first prototype records accelerometer and gyro data at 50 Hz on an ESP32-C3-DevKit-RUST-1
and detects turns on the board.

## Flash
    cd firmware && pio run -t upload
The first boot erases the log area (LED blue for a few seconds).

## Record
Press BOOT to start (LED green), hold it for 1 s to stop (LED off). It also stops at 1.5 MB (about 41 min).
There are 2 slots. Nothing is overwritten: when all are full, the LED blinks red 3 times.
5 red blinks mean an IMU or flash fault.

The LED flashes blue for 0.2 s when a turn is detected, about 2 s after the turn itself. The
count is saved in the recording and shown by `download.py`.

The CPU runs at 40 MHz while recording on battery. With a computer attached it stays at
80 MHz, because USB does not work at 40 MHz. If you plug in during a battery recording,
the board only shows up after you stop it.

## Download
Needs Python 3 and pyserial. Files go to `data/` as `.bin` (raw) and `.csv`.

    tools/download.py            # fetch new recordings
    tools/download.py --watch    # fetch each one as it becomes available
    tools/download.py --erase    # fetch, then free the slots
    tools/download.py --list | --start | --stop

CSV columns: `t_s, ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, temp_c` (temperature inside the
IMU, logged once a minute and blank in between).

## View
Needs matplotlib and numpy.

    tools/view.py                # all recordings, left/right arrows to switch
    tools/view.py data/X.csv     # one file
    tools/view.py --save DIR     # PNGs instead of a window

The bottom plot shows the net rotation over a 3 s window. A turn is counted when it exceeds
140° about the vertical axis, at least 5 s after the previous one. These thresholds are
guesses until there is pool data; change them at the top of
`tools/turns.py`, and in `firmware/src/turn_detector.h` for the board.
