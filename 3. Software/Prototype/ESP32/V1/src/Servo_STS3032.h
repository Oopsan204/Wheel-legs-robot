// -----------------------------------------------------------------------------
// Copyright (c) 2024 Mu Shibo
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
// -----------------------------------------------------------------------------

// Feetech STS3032 servo synchronous control command
// Usage: sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);

#ifndef _SERVO_STS3032_H
#define _SERVO_STS3032_H

#if defined(ARDUINO) && ARDUINO >= 100
#include "Arduino.h"
#else
#include "WProgram.h"
#endif

// Data structure definitions
typedef char s8;
typedef unsigned char u8;
typedef unsigned short u16;
typedef short s16;
typedef unsigned long u32;
typedef long s32;

// Memory table definitions
#define SMS_STS_ACC 41
#define INST_SYNC_WRITE 0x83

// Feetech serial servo communication layer protocol program
class SCS
{
public:
    SCS();
    SCS(u8 End);
    SCS(u8 End, u8 Level);
    void syncWrite(u8 ID[], u8 IDN, u8 MemAddr, u8 *nDat, u8 nLen); // Synchronous write command
public:
    u8 Level; // Servo return level
    u8 End;	  // Processor endian structure
    u8 Error; // Servo status
    u8 syncReadRxPacketIndex;
    u8 syncReadRxPacketLen;
    u8 *syncReadRxPacket;
    u8 *syncReadRxBuff;
    u16 syncReadRxBuffLen;
    u16 syncReadRxBuffMax;
    u32 syncTimeOut;

protected:
    virtual int writeSCS(unsigned char *nDat, int nLen) = 0;
    virtual int writeSCS(unsigned char bDat) = 0;
    virtual void rFlushSCS() = 0;
    virtual void wFlushSCS() = 0;

protected:
    void Host2SCS(u8 *DataL, u8 *DataH, u16 Data); // Split one 16-bit number into two 8-bit numbers
    int Ack(u8 ID);								   // Return acknowledgment
    int checkHead();							   // Frame header detection
};

// Feetech serial servo hardware interface layer program
class SCSerial : public SCS
{
public:
	SCSerial();
	SCSerial(u8 End);
	SCSerial(u8 End, u8 Level);

protected:
    int writeSCS(unsigned char *nDat, int nLen); // Output nLen bytes
    int writeSCS(unsigned char bDat);			 // Output 1 byte
    void rFlushSCS();							 //
    void wFlushSCS();							 //
public:
    unsigned long IOTimeOut; // Input/output timeout
    HardwareSerial *pSerial; // Serial port pointer
    int Err;

public:
	virtual int getErr() { return Err; }
};

// Feetech SMS/STS series serial servo application layer program
class SMS_STS : public SCSerial
{
public:
    virtual void SyncWritePosEx(u8 ID[], u8 IDN, s16 Position[], u16 Speed[], u8 ACC[]); // Synchronous write multiple servo position command
};

#endif
