using System;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

public sealed class TelemetryLogger : MonoBehaviour
{
    public struct Sample
    {
        public double t;
        public string runId;
        public int faultRotor;
        public float faultScale;
        public bool groundEffect;
        public Vector3 refPos;
        public float refYawDeg;
        public Vector3 pos;
        public Vector3 vel;
        public Quaternion att;
        public Vector3 omegaBody; // p, q, r
        public float w0, w1, w2, w3;
        public float thrCmd, pitchCmd, yawCmd, rollCmd;
    }

    [SerializeField] private string runId = "hover_01";
    [SerializeField] private int faultRotor = -1;
    [SerializeField] private float faultScale = 1f;
    [SerializeField] private bool groundEffect = true;
    [SerializeField] private string logsSubfolder = "Logs";
    [SerializeField] private int flushEveryTicks = 250;

    private Func<Sample> _sampler;
    private StreamWriter _writer;
    private string _path;
    private int _ticks;
    private bool _closed;

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public void Bind(Func<Sample> sampler) => _sampler = sampler;

    private void OnEnable()
    {
        _closed = false;
        string projectRoot = Directory.GetParent(Application.dataPath)?.FullName ?? Application.persistentDataPath;
        string dir = Path.Combine(projectRoot, logsSubfolder);
        Directory.CreateDirectory(dir);

        string stamp = DateTime.UtcNow.ToString("yyyyMMdd_HHmmss", Inv);
        _path = Path.Combine(dir, $"{Sanitize(runId)}_{stamp}.csv");

        _writer = new StreamWriter(_path, append: false, new UTF8Encoding(false));
        _writer.WriteLine(
            "t,run_id,fault_rotor,fault_scale,ground_effect," +
            "ref_x,ref_y,ref_z,ref_yaw_deg," +
            "x,y,z,vx,vy,vz,qx,qy,qz,qw,p,q,r," +
            "w0,w1,w2,w3,thr_cmd,pitch_cmd,yaw_cmd,roll_cmd"
        );
    }

    private void FixedUpdate()
    {
        if (_closed || _writer == null || _sampler == null) return;

        Sample s;
        try { s = _sampler(); }
        catch (Exception ex)
        {
            Debug.LogWarning($"[TelemetryLogger] Sampler failed: {ex.Message}");
            return;
        }

        string id = string.IsNullOrEmpty(s.runId) ? runId : s.runId;
        string line = string.Join(",",
            s.t.ToString("F6", Inv),
            CsvQuote(id),
            s.faultRotor.ToString(Inv),
            s.faultScale.ToString("F4", Inv),
            s.groundEffect ? "1" : "0",
            s.refPos.x.ToString("F5", Inv),
            s.refPos.y.ToString("F5", Inv),
            s.refPos.z.ToString("F5", Inv),
            s.refYawDeg.ToString("F3", Inv),
            s.pos.x.ToString("F5", Inv),
            s.pos.y.ToString("F5", Inv),
            s.pos.z.ToString("F5", Inv),
            s.vel.x.ToString("F5", Inv),
            s.vel.y.ToString("F5", Inv),
            s.vel.z.ToString("F5", Inv),
            s.att.x.ToString("F6", Inv),
            s.att.y.ToString("F6", Inv),
            s.att.z.ToString("F6", Inv),
            s.att.w.ToString("F6", Inv),
            s.omegaBody.x.ToString("F5", Inv),
            s.omegaBody.y.ToString("F5", Inv),
            s.omegaBody.z.ToString("F5", Inv),
            s.w0.ToString("F4", Inv),
            s.w1.ToString("F4", Inv),
            s.w2.ToString("F4", Inv),
            s.w3.ToString("F4", Inv),
            s.thrCmd.ToString("F5", Inv),
            s.pitchCmd.ToString("F5", Inv),
            s.yawCmd.ToString("F5", Inv),
            s.rollCmd.ToString("F5", Inv)
        );

        try
        {
            _writer.WriteLine(line);
            if (++_ticks % Math.Max(1, flushEveryTicks) == 0)
                _writer.Flush();
        }
        catch (Exception ex)
        {
            Debug.LogWarning($"[TelemetryLogger] Write failed: {ex.Message}");
            CloseOnce();
        }
    }

    private void OnDisable() => CloseOnce();
    private void OnApplicationQuit() => CloseOnce();

    private void CloseOnce()
    {
        if (_closed) return;
        _closed = true;

        if (_writer == null) return;
        try
        {
            _writer.Flush();
            _writer.Dispose();
            Debug.Log($"[TelemetryLogger] Wrote {_ticks} rows -> {_path}");
        }
        catch (Exception ex)
        {
            Debug.LogWarning($"[TelemetryLogger] Close failed: {ex.Message}");
        }
        finally
        {
            _writer = null;
        }
    }

    private static string Sanitize(string s)
    {
        foreach (char c in Path.GetInvalidFileNameChars())
            s = s.Replace(c, '_');
        return string.IsNullOrWhiteSpace(s) ? "run" : s;
    }

    private static string CsvQuote(string s) =>
        (s.IndexOfAny(new[] { ',', '"', '\n', '\r' }) >= 0)
            ? "\"" + s.Replace("\"", "\"\"") + "\""
            : s;
}