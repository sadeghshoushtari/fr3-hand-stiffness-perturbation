using System;
using System.Collections.Generic;

// Stand-in for the parts of MOSAIC's BaseBlock and JsonModel that the blocks use.
namespace MOSAIC.Components.Basics
{
    public abstract class BaseBlock
    {
        protected BaseBlock(string name, double desiredRate = 0) => Name = name;
        public string Name { get; }
        public IReadOnlyList<string>? Inputs { get; set; }
        public virtual int MinInputs => 1;
        public virtual int MaxInputs => 1;
        protected virtual string JsonTypeName => GetType().Name;
        protected virtual IReadOnlyList<object>? GetJsonParams() => null;
        protected abstract void OnReceive(object sender, object value);
        public object? Last { get; private set; }
        public void Publish(object value) => Last = value;
        public void Receive(object sender, object value) => OnReceive(sender, value);
        public IReadOnlyList<object>? JsonParams => GetJsonParams();
    }

    public sealed class JsonModel
    {
        public IReadOnlyList<object>? Params { get; init; }
        public IReadOnlyList<string>? Inputs { get; init; }
        public double? DesiredRate { get; init; }
        public string? Name { get; set; }
    }
}
