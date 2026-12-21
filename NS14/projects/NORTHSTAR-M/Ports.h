#pragma once
#include "Control.h"

bool PortsInit(const Profile *p);
void PortsSample(Sample *u, const Profile *p);
bool PortsConnect(void);
void PortsDisconnect(void);
bool PortsSend(const Frame *f, bool live);
