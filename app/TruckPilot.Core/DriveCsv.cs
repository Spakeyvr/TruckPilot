using System.Globalization;
using Microsoft.VisualBasic.FileIO;

namespace TruckPilot.Core;

/// <summary>Autopilot log fields and streaming replay for the app and map tools.</summary>
public sealed class DriveCsv : IDisposable
{
    private readonly TextFieldParser _reader;
    public string[] Header { get; }

    public DriveCsv(string path)
    {
        _reader = new TextFieldParser(new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite));
        _reader.SetDelimiters(",");
        _reader.TrimWhiteSpace = false;
        Header = _reader.ReadFields() ?? [];
    }

    public static string Field(string? value)
    {
        if (string.IsNullOrEmpty(value)) return "";
        if (value.AsSpan().IndexOfAny(",\"\r\n") < 0) return value;
        return "\"" + value.ReplaceLineEndings(" ").Replace("\"", "\"\"") + "\"";
    }

    public IEnumerable<string[]> Rows()
    {
        // Older wheel errors could spill onto the next line. Replay uses only
        // the telemetry before wheel_status, so keep that prefix when intact.
        int wheel = Array.IndexOf(Header, "wheel_status");
        int required = wheel < 0 ? Header.Length : wheel + 1;
        while (!_reader.EndOfData)
        {
            string[]? fields;
            try { fields = _reader.ReadFields(); }
            catch (MalformedLineException) { continue; }
            if (fields is { Length: > 0 } && fields.Length >= required &&
                double.TryParse(fields[0], NumberStyles.Float, CultureInfo.InvariantCulture, out _))
                yield return fields;
        }
    }

    public void Dispose() => _reader.Dispose();
}
