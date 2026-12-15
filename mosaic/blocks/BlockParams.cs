using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;

namespace MOSAIC.Models.Elastography;

/// <summary>Shared helpers of the projection blocks: "key:value" Params and row-major matrices in vectors.</summary>
internal static class BlockParams
{
    /// <summary>"key:value" entries of Params in order (keys lower case); entries without ':' are skipped.</summary>
    public static List<(string Key, string Value)> Parse(IEnumerable<object?> parameters) => parameters
        .Select(p => p?.ToString() ?? "")
        .Where(s => s.Contains(':'))
        .Select(s => s.Split(':', 2))
        .Select(kv => (kv[0].Trim().ToLowerInvariant(), kv[1].Trim()))
        .ToList();

    public static string Get(List<(string Key, string Value)> ps, string key, string fallback) =>
        ps.LastOrDefault(p => p.Key == key).Value ?? fallback;

    public static double Num(string s) => double.Parse(s.Trim(), CultureInfo.InvariantCulture);

    public static double[] Nums(string s) => s.Split(';', StringSplitOptions.RemoveEmptyEntries).Select(Num).ToArray();

    /// <summary>Matrix from a row-major vector with <paramref name="cols"/> columns.</summary>
    public static Matrix<double> Mat(Vector<double> v, int cols) =>
        Matrix<double>.Build.DenseOfRowMajor(v.Count / cols, cols, v.ToArray());

    /// <summary>Row-major vector of a matrix (the form the blocks publish).</summary>
    public static Vector<double> Flat(Matrix<double> m) => Vector<double>.Build.DenseOfArray(m.ToRowMajorArray());

    public static string Text(double v) => v.ToString("G6", CultureInfo.InvariantCulture);
}
