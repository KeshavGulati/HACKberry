#!/usr/bin/env python3
"""List cylindrical CAD surfaces to help locate HACKberry hinge axes."""

import re
from pathlib import Path

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.collections import Sequence_TDF_Label
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

PATTERN = re.compile(r"^R-(I|O|T)-(other1|\d+)$")
VERSION = re.compile(r" v\d+(?::\d+)?$")


def name(label):
    attribute = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attribute):
        return attribute.Get().ToExtString()
    return ""


def main():
    source = Path("HACKberry/HACKberry_3Dmodel/STEP/HACKberry_R.stp")
    document = TDocStd_Document(TCollection_ExtendedString("STEP"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(source)) != IFSelect_RetDone:
        raise RuntimeError("STEP read failed")
    reader.Transfer(document)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())

    def walk(label, location, finger=0):
        components = Sequence_TDF_Label()
        XCAFDoc_ShapeTool.GetComponents_s(label, components)
        for component in components:
            referred = TDF_Label()
            if not XCAFDoc_ShapeTool.GetReferredShape_s(component, referred):
                continue
            occurrence = name(component)
            part = VERSION.sub("", occurrence)
            shape = tool.GetShape_s(component)
            global_location = location.Multiplied(shape.Location())
            match = re.match(r"^R-O v\d+:(\d+)$", occurrence)
            next_finger = int(match.group(1)) if match else finger
            if PATTERN.fullmatch(part) and (not part.startswith("R-O-") or next_finger == 1):
                located = tool.GetShape_s(referred).Moved(global_location)
                rows = set()
                explorer = TopExp_Explorer(located, TopAbs_FACE)
                while explorer.More():
                    face = TopoDS.Face(explorer.Current())
                    surface = BRepAdaptor_Surface(face)
                    if surface.GetType() == GeomAbs_Cylinder:
                        cylinder = surface.Cylinder()
                        axis = cylinder.Axis()
                        point = axis.Location()
                        direction = axis.Direction()
                        if abs(direction.X()) > 0.95:
                            rows.add((
                                round(cylinder.Radius(), 3),
                                round(point.Y(), 3), round(point.Z(), 3),
                                round(direction.X(), 2), round(direction.Y(), 2),
                                round(direction.Z(), 2),
                            ))
                    explorer.Next()
                print(f"\n{part} [{occurrence}]")
                for row in sorted(rows):
                    print("  r={:6.3f} axis-point-yz=({:8.3f},{:8.3f}) dir=({:4.1f},{:4.1f},{:4.1f})".format(*row))
            else:
                walk(referred, global_location, next_finger)

    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    for root in roots:
        walk(root, TopLoc_Location())


if __name__ == "__main__":
    main()
