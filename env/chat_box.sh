#!/bin/bash
set -x
chat_path="/home/qcraft/Downloads"
appimage="$chat_path/Chatbox-1.16.4-x86_64.AppImage"

if [ -f "$appimage" ]; then
    echo "Starting Chatbox..."
    chmod +x "$appimage"
    cd $chat_path && ./Chatbox-1.16.4-x86_64.AppImage --no-sandbox
else
    echo "Chatbox not found at: $appimage"
    exit 1
fi