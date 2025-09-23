# Stellarium Motion Control with IMU(AHRS)

This project reads orientation data (Pitch, Yaw) from an IMU sensor (e.g., JY901)  
and sends **relative angle deltas** to the [Stellarium Remote Control Plugin](https://stellarium.org/)  
via the **`/api/main/move`** endpoint to control the Stellarium view in real time.

---

## Features

- Reads IMU(AHRS) data over USB serial
- Parses accelerometer, gyroscope, and angle values
- Sends **position of IMU(AHRS)** (Az, Alt) to Stellarium
- Enables smooth real-time view control

---

## Requirements

- Python 3.8+
- Stellarium (Remote Control Plugin enabled)
- Dependencies:
  ```bash
  pip install pyserial requests 
  ```

---

## Usage

1. Start Stellarium and enable the **Remote Control Plugin**
   (default port: `8090`).

2. Edit Stellarium API URL in the code:

   ```python
   STELLARIUM_MOVE_URL = "http://<stellarium_pc_ip>:8090/api/main/move"
   ```

3. Check and update serial port settings:

   ```python
   port = '/dev/ttyUSB0'   # Example: 'COM3' on Windows
   baud = 9600
   ```

4. Run the program:

   ```bash
   python <script_name.py>
   ```

5. Move the IMU sensor and the Stellarium view will move accordingly.

---

## File Structure

```
.
├── main.py       # Main application code
├── README.md     # Project documentation
└── LICENSE       # MIT License
```

---

## Developers

* [Fermion08](https://github.com/Fermion08)
* [anchovy0212](https://github.com/anchovy0212)

---

## License

This project is licensed under the [MIT License](LICENSE).
