#pragma once

enum class ConnType { USB, CAN };

inline constexpr ConnType CONN_TYPE = ConnType::USB;   // <- hier umschalten