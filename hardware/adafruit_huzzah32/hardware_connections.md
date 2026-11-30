Adafruit LSM6DSOX + LIS3MDL (9-DoF)                              HUZZAH32 Feather

vin========================================================> 3V
gnd========================================================> GND
scl========================================================> SCL (GPIO22)
sda========================================================> SDA (GPIO23)


Button                                                          HUZZAH32 Feather
pin1=======================================================> A10 / GPIO27 (driven LOW in firmware as virtual ground)
pin2=======================================================> A5  / GPIO4  (INPUT_PULLUP)

Note: the HUZZAH32 Feather only breaks out a single GND pin on its header, reserved
here for the IMU. The button instead uses a spare GPIO (27) held LOW in firmware to
act as its ground leg. Avoid A2/GPIO34, A3/GPIO39, A4/GPIO36, A13/GPIO35 for this -
that whole pin group is ADC-input-only with no output driver and no internal pull
resistor, so it can't source a pull-up or sink a ground reference.

Manuals saved in docs/:
- adafruit-huzzah32-esp32-feather.pdf
