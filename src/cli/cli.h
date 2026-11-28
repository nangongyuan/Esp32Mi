// Serial command channel, see cli.cpp.
#pragma once

void cli_begin(void);
void cli_tick(void);  // call from loop(); never blocks on the network
