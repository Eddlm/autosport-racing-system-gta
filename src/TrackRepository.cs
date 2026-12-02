// The track folder scan the menu lists from.
using GTA.Math;
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Xml;

namespace ARS
{
    public static class TrackRepository
    {
        public static XmlDocument Load(string path)
        {
            XmlDocument document = new XmlDocument();
            document.Load(path);
            return document;
        }

        public static TrackStartInfo ComputeTrackStartInfo(string path)
        {
            XmlDocument document = Load(path);
            XmlNodeList points = document.SelectNodes("//Route/Point");
            int count = points.Count;

            List<Vector3> positions = new List<Vector3>(count);
            List<float> widths = new List<float>(count);

            if (count == 0)
            {
                // V2 file: anchors, not points. Expand through the SAME entry the loader
                // uses, so this menu path reads the identical ~1 m lattice and the ±5-node
                // heading window means ±5 m here too (his expand-then-hand-over ruling).
                XmlNodeList anchors = document.SelectNodes("//Route/Anchor");
                if (anchors == null || anchors.Count < 2) return null;
                XmlNode dataNode = document.SelectSingleNode("Data");
                XmlAttribute versionAttr = dataNode == null ? null : dataNode.Attributes["Version"];
                if (versionAttr == null || !TrackLoader.IsExpandableVersion(versionAttr.InnerText))
                {
                    // say why rather than letting the track vanish from the menu silently
                    GTA.UI.Notify("~r~Track skipped: this route format version cannot be read.");
                    return null;
                }
                if (!TrackLoader.ExpandRouteForStartInfo(anchors, out positions, out widths)) return null;
                count = positions.Count;
                if (count == 0) return null;
            }
            else
            {
                foreach (XmlElement e in points)
                {
                    float x = 0f, y = 0f, z = 0f, w = 10f;
                    float.TryParse(e.SelectSingleNode("X")?.InnerText, NumberStyles.Float, CultureInfo.InvariantCulture, out x);
                    float.TryParse(e.SelectSingleNode("Y")?.InnerText, NumberStyles.Float, CultureInfo.InvariantCulture, out y);
                    float.TryParse(e.SelectSingleNode("Z")?.InnerText, NumberStyles.Float, CultureInfo.InvariantCulture, out z);
                    float.TryParse(e.SelectSingleNode("Wide")?.InnerText, NumberStyles.Float, CultureInfo.InvariantCulture, out w);
                    positions.Add(new Vector3(x, y, z));
                    widths.Add(w);
                }
            }

            bool isCircuit = positions[0].DistanceTo(positions[count - 1]) <= 20f;
            Func<int, int> clampOrWrap = node => isCircuit ? ((node % count) + count) % count : (int)ARS.Clamp(node, 0, count - 1);

            Vector3 start = positions[0];
            Vector3 ahead = positions[clampOrWrap(5)];
            Vector3 behind = positions[clampOrWrap(-5)];
            Vector3 forward = (ahead - behind).Normalized;
            forward.Z = 0f;
            Vector3 left = Vector3.Cross(Vector3.WorldUp, forward).Normalized;
            float startHalfWidthMetres = Math.Max(widths[0], 2f);

            return new TrackStartInfo
            {
                TrackPath = path,
                StartPosition = start,
                JoinPosition = start + left * startHalfWidthMetres
            };
        }

        public static List<string> ReadTrackTags(string path)
        {
            XmlDocument document = Load(path);
            List<string> tags = new List<string> { Path.GetFileName(path).ToLowerInvariant() };
            foreach (XmlNode node in document.SelectNodes("//Tags/*")) tags.Add(node.InnerText.ToLowerInvariant());
            return tags;
        }

    }
}
