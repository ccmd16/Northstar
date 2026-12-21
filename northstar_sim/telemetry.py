"""Shared table format for automated experiments and the live console."""
from __future__ import annotations
import csv
import io
import json
import math
from pathlib import Path

AXES=("L217","L117","Lwheel","R217","R117","Rwheel")
HIPS=("L217","L117","R217","R117")

def flattened(sample):
    row={}
    for key,value in sample.items():
        if key=="first_stop":
            row["first_stop_time_s"]=value["time_s"] if value else ""
            row["first_stop_code"]=value["code"] if value else ""
            row["first_stop_reason"]=value["reason"] if value else ""
        elif key=="other_contacts":
            row[key]=",".join(value)
        elif isinstance(value,(tuple,list)):
            labels={6:AXES,4:HIPS,2:("L","R")}[len(value)]
            for name,item in zip(labels,value):
                row[key+"_"+name]=item
        else:
            row[key]=value
    return {k:round(float(v),8) if isinstance(v,float) else v for k,v in row.items()}

def as_csv(rows):
    f=io.StringIO(newline="")
    writer=None
    for sample in rows:
        row=flattened(sample)
        if writer is None:
            writer=csv.DictWriter(f,list(row))
            writer.writeheader()
        writer.writerow(row)
    return f.getvalue().encode("utf-8-sig")
