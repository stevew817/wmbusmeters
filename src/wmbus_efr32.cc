/*
 Copyright (C) 2020 Fredrik Öhrström (gpl-3.0-or-later)
 Copyright (C) 2022 Steven Cooreman (gpl-3.0-or-later)

 This program is free software: you can redistribute it and/or modify
 it under the terms of the GNU General Public License as published by
 the Free Software Foundation, either version 3 of the License, or
 (at your option) any later version.

 This program is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 GNU General Public License for more details.

 You should have received a copy of the GNU General Public License
 along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#include"wmbus.h"
#include"wmbus_common_implementation.h"
#include"wmbus_utils.h"
#include"serial.h"

#include<assert.h>
#include<fcntl.h>
#include<grp.h>
#include<pthread.h>
#include<semaphore.h>
#include<string.h>
#include<errno.h>
#include<sys/stat.h>
#include<sys/types.h>
#include<unistd.h>
#include<algorithm>

using namespace std;

struct WMBusEFR32 : public virtual BusDeviceCommonImplementation
{
    bool ping();
    string getDeviceId();
    string getDeviceUniqueId();
    LinkModeSet getLinkModes();
    void deviceReset();
    bool deviceSetLinkModes(LinkModeSet lms);
    LinkModeSet supportedLinkModes() {
        return
            T1_bit | C1_bit;
    }
    int numConcurrentLinkModes() { return 0; }
    bool canSetLinkModes(LinkModeSet lms)
    {
        if (lms.empty()) return false;
        return supportedLinkModes().supports(lms);
    }

    void processSerialData();
    void simulate();

    WMBusEFR32(string bus_alias, shared_ptr<SerialDevice> serial, shared_ptr<SerialCommunicationManager> manager);
    ~WMBusEFR32() { }

private:
    vector<uchar> read_buffer_;
    vector<uchar> received_payload_;

    LinkModeSet link_modes_ {};

    FrameStatus checkEFR32Frame(vector<uchar> &data,
                                size_t *parsed_length);
};

shared_ptr<BusDevice> openEFR32(Detected detected, shared_ptr<SerialCommunicationManager> manager, shared_ptr<SerialDevice> serial_override)
{
    assert(detected.found_file != "");

    string bus_alias = detected.specified_device.bus_alias;
    string device = detected.found_file;
    assert(device != "");

    if (serial_override)
    {
        WMBusEFR32 *imp = new WMBusEFR32(bus_alias, serial_override, manager);
        imp->markAsNoLongerSerial();
        return shared_ptr<BusDevice>(imp);
    }

    auto serial = manager->createSerialDeviceTTY(device.c_str(), detected.found_bps, PARITY::NONE, "efr32");
    WMBusEFR32 *imp = new WMBusEFR32(bus_alias, serial, manager);
    return shared_ptr<BusDevice>(imp);
}

WMBusEFR32::WMBusEFR32(string bus_alias, shared_ptr<SerialDevice> serial, shared_ptr<SerialCommunicationManager> manager) :
    BusDeviceCommonImplementation(bus_alias, DEVICE_EFR32, manager, serial, true)
{
    reset();
}

bool WMBusEFR32::ping()
{
    verbose("(efr32) ping (not implemented)\n");
    return true;
}

string WMBusEFR32::getDeviceId()
{
    return "efr32";
}

string WMBusEFR32::getDeviceUniqueId()
{
    return "?";
}

LinkModeSet WMBusEFR32::getLinkModes()
{
    return link_modes_;
}

void WMBusEFR32::deviceReset()
{
    // No device specific settings needed right now.
    // The common code in wmbus.cc reset()
    // will open the serial device and potentially
    // set the link modes properly.
}

bool WMBusEFR32::deviceSetLinkModes(LinkModeSet lms)
{
    if (serial()->readonly()) return true; // Feeding from stdin or file.

    if (!canSetLinkModes(lms))
    {
        string modes = lms.hr();
        error("(efr32) setting link mode(s) %s is not supported\n", modes.c_str());
    }

    // Do not actually try to change the link mode, we assume it is T1/C1.
    return true;
}

void WMBusEFR32::simulate()
{
}

void WMBusEFR32::processSerialData()
{
    vector<uchar> data;

    // Receive and accumulated serial data until a full frame has been received.
    serial()->receive(&data);

    LOCK_WMBUS_RECEIVING_BUFFER(processSerialData);

    read_buffer_.insert(read_buffer_.end(), data.begin(), data.end());

    size_t parsed_length;

    for (;;)
    {
        FrameStatus status = checkEFR32Frame(read_buffer_, &parsed_length);

        if (status == PartialFrame)
        {
            // Partial frame, stop eating.
            break;
        }
        if (status == TextAndNotFrame)
        {
            // Remove detected text from buffer
            std::string received(read_buffer_.begin(), read_buffer_.begin()+parsed_length);
            read_buffer_.erase(read_buffer_.begin(), read_buffer_.begin()+parsed_length);

            // Strip trailing newline before printing
            if (received[received.length() - 1] == '\n')
            {
                received.erase(received.length() - 1);
            }

            if (received[received.length() - 1] == '\r')
            {
                received.erase(received.length() - 1);
            }

            verbose("(efr32) says: \"%s\"\n", received.c_str());
        }
        if (status == ErrorInFrame)
        {
            verbose("(efr32) protocol error in message received!\n");
            string msg = bin2hex(read_buffer_);
            debug("(efr32) protocol error \"%s\"\n", msg.c_str());
            read_buffer_.clear();
            break;
        }
        if (status == FullFrame)
        {
            read_buffer_.erase(read_buffer_.begin(), read_buffer_.begin()+parsed_length);
            // Telegram has been passed to the core in checkEFR32Frame
        }
    }
}

FrameStatus WMBusEFR32::checkEFR32Frame( vector<uchar> &data,
                                         size_t *parsed_length )
{
    vector<uchar> payload;
    *parsed_length = 0;
    if (data.size() == 0) return PartialFrame;

    if (isDebugEnabled())
    {
        string s  = safeString(data);
        debug("(efr32) checkEFR32Frame \"%s\"\n", s.c_str());
    }

    size_t eolp = 0;
    // Look for end of line
    for (; eolp < data.size(); ++eolp) {
        if (data[eolp] == '\n') break; // Expect CRLF, look for LF ('\n')
    }
    if (eolp >= data.size())
    {
        debug("(efr32) no eol found yet, partial frame\n");
        return PartialFrame;
    }
    eolp++; // Point to byte after CRLF.
    *parsed_length = eolp; // If we found the newline marker, we'll parse everything on the line.
    // Normally it is CRLF, but enable code to handle single LF as well.
    int eof_len = data[eolp-2] == '\r' ? 2 : 1;
    // If it was a CRLF then eof_len == 2, else it is 1.
    if (data[0] != 'R' || data[1] != 'X' || data[2] != ':')
    {
        // wmbus telegrams should start with 'RX'
        debug("(efr32) no leading 'RX:' so it is text and no frame\n");
        return TextAndNotFrame;
    }

    // Eat RX
    auto start = data.begin();
    auto stop = std::find(start, data.end(), ':');
    if (stop == data.end()) {
        debug("(efr32) not enough delimiters\n");
        return ErrorInFrame;
    }

    debug("(efr32) RX:\n");
    start = stop + 1;

    // Eat timestamp
    stop = std::find(start, data.end(), ':');
    if (stop == data.end()) {
        debug("(efr32) not enough delimiters\n");
        return ErrorInFrame;
    }

    string ts = std::string(start, stop);
    debug("(efr32) timestamp %s\n", ts.c_str());
    start = stop + 1;

    // Eat RSSI
    stop = std::find(start, data.end(), ':');
    if (stop == data.end()) {
        debug("(efr32) not enough delimiters\n");
        return ErrorInFrame;
    }

    string rssi = std::string(start, stop);
    debug("(efr32) rssi %s\n", rssi.c_str());
    start = stop + 1;

    // Eat mode
    stop = std::find(start, data.end(), ':');
    if (stop == data.end()) {
        debug("(efr32) not enough delimiters\n");
        return ErrorInFrame;
    }

    string mode = std::string(start, stop);
    debug("(efr32) mode %s\n", mode.c_str());
    start = stop + 1;

    // Eat frame type
    stop = std::find(start, data.end(), ':');
    if (stop == data.end()) {
        debug("(efr32) not enough delimiters\n");
        return ErrorInFrame;
    }

    string type = std::string(start, stop);
    debug("(efr32) type %s\n", type.c_str());
    start = stop + 1;

    // Convert ASCII hex packet to binary
    vector<uchar> hex;
    hex.insert(hex.end(), start, data.begin()+eolp-eof_len); // Remove CRLF
    payload.clear();
    bool ok = hex2bin(hex, &payload);
    if (!ok)
    {
        string s = safeString(hex);
        debug("(efr32) bad hex \"%s\"\n", s.c_str());
        warning("(efr32) warning: malformatted ASCII hex, ignoring telegram.\n");
        return ErrorInFrame;
    }

    if (type.compare("A") == 0) {
        ok = trimCRCsFrameFormatA(payload);
    } else if (type.compare("B") == 0) {
        ok = trimCRCsFrameFormatB(payload);
    } else {
        warning("(efr32) unrecognized frame type %s\n", type.c_str());
        return ErrorInFrame;
    }

    if (!ok)
    {
        warning("(efr32) CRC check fail on frame type %s mode %s! Ignoring telegram!\n", type.c_str(), mode.c_str());
        return ErrorInFrame;
    }
    debug("(efr32) received full frame\n");

    AboutTelegram about("efr32", atoi(rssi.c_str()), FrameType::WMBUS);
    handleTelegram(about, payload);

    return FullFrame;
}

AccessCheck detectEFR32(Detected *detected, shared_ptr<SerialCommunicationManager> manager)
{
    // Assume 115200 unless told otherwise
    int bps = 115200;
    if (!detected->specified_device.bps.empty())
    {   
        bps = atoi(detected->specified_device.bps.c_str());
        // Unparsable string results in default
        if (bps == 0)
        {
            verbose("(efr32) could not parse baudrate, setting back to 115200\n");
            bps = 115200;
        }
    }

    // Open the serial port. If this is successful, assume device is there.
    auto serial = manager->createSerialDeviceTTY(detected->found_file.c_str(), bps, PARITY::NONE, "detect efr32");
    serial->disableCallbacks();
    bool ok = serial->open(false);
    if (!ok) return AccessCheck::NoSuchDevice;

    serial->close();

    detected->setAsFound("efr32", BusDeviceType::DEVICE_EFR32, bps, false, parseLinkModes("t1,c1"));
    verbose("(efr32) Assuming EFR32 on %s (%d baud)\n", detected->found_file.c_str(), bps);

    return AccessCheck::AccessOK;
}
