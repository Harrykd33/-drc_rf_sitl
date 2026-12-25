#pragma once
#include <string>
#include <vector>

std::vector<std::string> list_host_serial_ports();
bool connect_host_serial(const std::string& port, unsigned baud);
void disconnect_host_serial();
std::string host_serial_status();

// Called only by the SITL worker.
void pump_host_serial_rx();
void pump_host_serial_tx();
