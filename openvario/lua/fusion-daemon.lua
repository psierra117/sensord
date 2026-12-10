-- SPDX-License-Identifier: GPL-3.0-or-later
-- Copyright (C) 2026 The openvario project
-- sensord fusion, OpenSoar quick menu (FusionOpenSoar.xci)
-- Sensor daemon: switch between the classic sensord and sensord fusion (OpenSoar, on the ground)
-- XCSoar's Lua has no io/os library: the shell helper writes its text to
-- a file in /run, which is read back with the HTTP client (file://).

local out = "/run/sensord-fusion-xcsoar.txt"

xcsoar.fire_legacy_event("Run",
  "/usr/bin/sensord-fusion-xcsoar daemon > " .. out .. " 2>&1")

local ok, response = pcall(function()
  return xcsoar.http.Request:new("file://" .. out):perform()
end)

if ok and response.body and response.body ~= "" then
  alert(response.body)
else
  alert("sensord fusion: no answer")
end
