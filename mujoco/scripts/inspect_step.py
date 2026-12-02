#!/usr/bin/env python3
"""Print the product hierarchy stored in a STEP file using OpenCascade."""

import argparse
from pathlib import Path

from OCP.collections import Sequence_TDF_Label
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool


def label_name(label: TDF_Label) -> str:
    attribute = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attribute):
        return attribute.Get().ToExtString()
    return "<unnamed>"


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("step_file", type=Path)
    parser.add_argument("--max-depth", type=int, default=20)
    args = parser.parse_args()

    document = TDocStd_Document(TCollection_ExtendedString("STEP"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(args.step_file)) != IFSelect_RetDone:
        raise RuntimeError(f"Could not read {args.step_file}")
    if not reader.Transfer(document):
        raise RuntimeError(f"Could not transfer {args.step_file}")

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())

    def walk(label: TDF_Label, path: tuple[str, ...], depth: int) -> None:
        print("  " * depth + " > ".join((*path, label_name(label))))
        if depth >= args.max_depth:
            return
        components = Sequence_TDF_Label()
        XCAFDoc_ShapeTool.GetComponents_s(label, components)
        for component in components:
            referred = TDF_Label()
            if XCAFDoc_ShapeTool.GetReferredShape_s(component, referred):
                walk(referred, (*path, label_name(component)), depth + 1)

    roots = Sequence_TDF_Label()
    shape_tool.GetFreeShapes(roots)
    for root in roots:
        walk(root, (), 0)


if __name__ == "__main__":
    main()
