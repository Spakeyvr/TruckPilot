using System.Runtime.InteropServices;
using System.Text;

namespace TruckPilot.App;

/// <summary>Readable names for key bindings ("F5", "Num 3", "Wheel button 7").</summary>
internal static class KeyNames
{
    public static string Describe(Binding b)
    {
        var parts = new List<string>(2);
        if (b.Key != 0) parts.Add(Key(b.Key));
        if (b.WheelButton >= 0) parts.Add($"Wheel button {b.WheelButton + 1}");
        return parts.Count == 0 ? "not set" : string.Join(" or ", parts);
    }

    public static string Key(int vk)
    {
        if (vk >= 0x70 && vk <= 0x87) return $"F{vk - 0x6F}";
        if (vk >= 0x30 && vk <= 0x39) return ((char)vk).ToString();
        if (vk >= 0x41 && vk <= 0x5A) return ((char)vk).ToString();
        if (vk >= 0x60 && vk <= 0x69) return $"Num {vk - 0x60}";
        string? named = vk switch
        {
            0x08 => "Backspace", 0x09 => "Tab", 0x0D => "Enter", 0x10 => "Shift", 0x11 => "Ctrl", 0x12 => "Alt", 0x13 => "Pause",
            0x14 => "Caps Lock", 0x20 => "Space", 0x21 => "Page Up", 0x22 => "Page Down", 0x23 => "End", 0x24 => "Home",
            0x25 => "Left", 0x26 => "Up", 0x27 => "Right", 0x28 => "Down", 0x2D => "Insert", 0x2E => "Delete",
            0x6A => "Num *", 0x6B => "Num +", 0x6D => "Num -", 0x6E => "Num .", 0x6F => "Num /", 0x90 => "Num Lock", 0x91 => "Scroll Lock",
            0xA0 => "Left Shift", 0xA1 => "Right Shift", 0xA2 => "Left Ctrl", 0xA3 => "Right Ctrl", 0xA4 => "Left Alt", 0xA5 => "Right Alt",
            _ => null,
        };
        if (named != null) return named;
        // punctuation keys: whatever the keyboard layout prints on them
        uint ch = MapVirtualKey((uint)vk, 2);
        if (ch != 0 && (ch & 0x80000000) == 0) return ((char)ch).ToString().ToUpperInvariant();
        var text = new StringBuilder(32);
        uint scan = MapVirtualKey((uint)vk, 0);
        return GetKeyNameText((int)(scan << 16), text, text.Capacity) > 0 ? text.ToString() : $"Key {vk}";
    }

    [DllImport("user32.dll")] private static extern uint MapVirtualKey(uint code, uint mapType);
    [DllImport("user32.dll", CharSet = CharSet.Unicode)] private static extern int GetKeyNameText(int lParam, StringBuilder text, int size);
}
