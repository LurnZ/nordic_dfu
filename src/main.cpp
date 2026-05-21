#include "serialPort.h"
#include <string>
#include <thread>
#include <iostream>

static const std::string defaultSerialPort = "/dev/ttyS3";

extern bool serial_dfu_transport_init(SerialPort *serialPort, char *dir);

int main(int argc, char **argv)
{
    uint8_t trigger[36] = {0};
    trigger[0] = 0x5A;
    trigger[1] = 0xC6;
    trigger[2] = 0xBA;

    std::cout << "xv-dfu start" << std::endl;

    SerialPort::OpenOptions opts;
    opts.autoOpen = true;
    opts.baudRate = SerialPort::BaudRate::BR1000000;
    opts.dataBits = SerialPort::DataBits8;
    opts.stopBits = SerialPort::StopBits1;
    opts.parity = SerialPort::ParityNone;
    opts.xany = false;
    opts.xoff = false;
    opts.xon = false;

    char *dir = (argc > 1) ? argv[1] : nullptr;

    /* Step 1: send DFU trigger at 1Mbaud (app baud rate) */
    SerialPort *port = new SerialPort(defaultSerialPort, opts);
    if (!port || !port->isOpen()) {
        std::cerr << "FAIL: cannot open " << defaultSerialPort << " at 1Mbaud" << std::endl;
        return 1;
    }
    std::cout << "Opened " << defaultSerialPort << " at 1Mbaud" << std::endl;

    port->write(trigger, sizeof(trigger));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    port->close();

    /* Step 2: wait for bootloader, reopen at 115200 */
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    delete port;
    opts.baudRate = SerialPort::BaudRate::BR115200;
    port = new SerialPort(defaultSerialPort, opts);
    if (!port || !port->isOpen()) {
        std::cerr << "FAIL: cannot open " << defaultSerialPort << " at 115200" << std::endl;
        return 1;
    }
    std::cout << "Opened " << defaultSerialPort << " at 115200" << std::endl;

    /* Step 3: run DFU */
    bool ok = serial_dfu_transport_init(port, dir);
    port->close();

    if (ok)
        std::cout << "DFU SUCCESS" << std::endl;
    else
        std::cerr << "DFU FAILED" << std::endl;

    /* Step 4: reopen at 1Mbaud (back to app) */
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    delete port;
    opts.baudRate = SerialPort::BaudRate::BR1000000;
    port = new SerialPort(defaultSerialPort, opts);

    std::cout << "Exit" << std::endl;
    return ok ? 0 : 1;
}
