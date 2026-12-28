"""Editable engineering estimates. SI except where the inspector specifies units."""

PROPERTIES = {
    "brSlope": ("Remanence slope", "%/°C", -.11, -.3, .05),
    "magMu": ("Recoil permeability", "μr", 1.05, 1, 2),
    "magDensity": ("Magnet density", "kg/m³", 7500., 2000, 10000),
    "magLimit": ("Magnet rating", "°C", 80., 20, 500),
    "rho20": ("Resistivity at 20 °C", "nΩ·m", 17.24, 10, 100),
    "alpha": ("Resistance slope", "%/°C", .393, 0, .6),
    "wireK": ("Wire conductivity", "W/mK", 385., 10, 500),
    "wireCapacity": ("Vol. heat capacity", "MJ/m³K", 3.45, .1, 10),
    "ironK": ("Steel conductivity", "W/mK", 24., 1, 100),
    "ironDensity": ("Steel density", "kg/m³", 7650., 4000, 9000),
}

PRESETS = {
    "magnet": {
        "NdFeB · standard": (1.22, -.11, 1.05, 7500., 80.),
        "NdFeB · N35": (1.21, -.12, 1.05, 7500., 80.),
        "NdFeB · N42": (1.315, -.12, 1.05, 7500., 80.),
        "NdFeB · N52": (1.45, -.12, 1.05, 7500., 60.),
        "NdFeB · N35H": (1.21, -.12, 1.05, 7500., 120.),
        "Samarium cobalt": (1.05, -.035, 1.05, 8300., 250.),
        "Hard ferrite": (.4, -.2, 1.1, 4900., 200.),
    },
    "copper": {
        "Annealed copper · 100% IACS": (17.24, .393, 385., 3.45),
        "Oxygen-free copper · 101% IACS": (17.07, .397, 391., 3.45),
        "Hard-drawn copper · 97% IACS": (17.77, .381, 377., 3.45),
        "Aluminum · 1350": (28., .408, 234., 2.43),
        "Copper alloy · 85% IACS": (20.28, .334, 330., 3.45),
    },
    "iron": {
        "Electrical steel · standard": (1200., 1.65, 1.9, 24., 7650., .35, 35.),
        "Low-loss silicon steel": (1800., 1.6, 1., 21., 7600., .35, 35.),
        "High-saturation steel": (1000., 1.85, 3., 32., 7800., .35, 35.),
        "Cobalt iron": (1600., 2.2, 2.8, 30., 8120., .35, 35.),
        "Soft magnetic composite": (450., 1.45, 5., 16., 7400., .35, 35.),
    },
}
KEYS = dict(magnet="br brSlope magMu magDensity magLimit", copper="rho20 alpha wireK wireCapacity",
            iron="mu knee loss ironK ironDensity lossGauge eddyShare")


def laminated_grade(project):
    values = tuple(project[k] for k in KEYS["iron"].split()[:5])
    return values != PRESETS["iron"]["Soft magnetic composite"][:5]


def material(group, name):
    if not isinstance(name, str) or name not in PRESETS[group]:
        raise ValueError(f"Unknown {group} material.")
    values = dict(zip(KEYS[group].split(), PRESETS[group][name], strict=True))
    if group == "iron":
        values["laminated"] = laminated_grade(values)
    return values


def identify(project, group):
    if group == "iron" and "laminated" in project and project["laminated"] != laminated_grade(project):
        return "Custom"
    values = tuple(project[k] for k in KEYS[group].split())
    return next((name for name, row in PRESETS[group].items() if row == values), "Custom")
