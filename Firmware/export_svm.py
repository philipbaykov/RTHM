#!/usr/bin/env python3
"""Export the trained sklearn AF SVM artifact to a self-contained C header.

Usage: python export_svm.py af_svm_model.joblib main/svm_model.h
The generated header contains the support vectors and all preprocessing values.
"""
import sys
import joblib
import numpy as np

if len(sys.argv) != 3:
    raise SystemExit("usage: export_svm.py MODEL.joblib OUTPUT.h")
artifact = joblib.load(sys.argv[1])
model = artifact["model"]
imp = model.named_steps["simpleimputer"]
scaler = model.named_steps["standardscaler"]
svc = model.named_steps["svc"]
sv = np.asarray(svc.support_vectors_, dtype=np.float32)
dual = np.asarray(svc.dual_coef_[0], dtype=np.float32)

with open(sys.argv[2], "w") as f:
    f.write("/* Auto-generated from af_svm_model.joblib. Do not edit by hand. */\n")
    f.write("#pragma once\n#include <stdint.h>\n\n")
    f.write(f"#define SVM_N_FEATURES {sv.shape[1]}\n")
    f.write(f"#define SVM_N_SUPPORT_VECTORS {sv.shape[0]}\n")
    f.write(f"#define SVM_GAMMA {float(svc._gamma):.12g}f\n")
    f.write(f"#define SVM_INTERCEPT {float(svc.intercept_[0]):.12g}f\n")
    f.write(f"#define SVM_THRESHOLD {float(artifact['threshold']):.12g}f\n\n")
    for name, arr in (("svm_imputer_medians", imp.statistics_),
                      ("svm_scaler_mean", scaler.mean_),
                      ("svm_scaler_scale", scaler.scale_)):
        vals = ", ".join(f"{float(x):.10g}f" for x in arr)
        f.write(f"static const float {name}[SVM_N_FEATURES] = {{{vals}}};\n")
    f.write("\nstatic const float svm_dual_coef[SVM_N_SUPPORT_VECTORS] = {\n")
    for i in range(0, len(dual), 8):
        f.write("    " + ", ".join(f"{float(x):.9g}f" for x in dual[i:i+8]) + ",\n")
    f.write("};\n\n")
    f.write("static const float svm_support_vectors[SVM_N_SUPPORT_VECTORS][SVM_N_FEATURES] = {\n")
    for row in sv:
        f.write("    {" + ", ".join(f"{float(x):.9g}f" for x in row) + "},\n")
    f.write("};\n")
print(f"Exported {sv.shape[0]} support vectors, threshold={artifact['threshold']:.12g}")
