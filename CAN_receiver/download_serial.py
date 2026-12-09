import serial

# Configure serial port
port = "COM7"  # Update with your serial port
baudrate = 115200
output_file = "can_livina.txt"

with serial.Serial(port, baudrate, timeout=90) as ser:
    print("Waiting for file transfer...")
    data = ser.read_until(b"END_FILE_TRANSFER").decode()
    
    if "START_FILE_TRANSFER" in data:
        file_content = data.split("START_FILE_TRANSFER")[1].split("END_FILE_TRANSFER")[0]
        
        # Save to a file
        with open(output_file, "w") as f:
            f.write(file_content)
        print(f"File saved to {output_file}")
    else:
        print("No file transfer detected.")