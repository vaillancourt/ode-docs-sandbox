/*************************************************************************
 *                                                                       *
 * Open Dynamics Engine, Copyright (C) 2001,2002 Russell L. Smith.       *
 * All rights reserved.  Email: russ@q12.org   Web: www.q12.org          *
 *                                                                       *
 * Documentation figure generator.                                       *
 * Copyright (C) 2026 Simlog Inc. and contributors.                      *
 *                                                                       *
 * This library is free software; you can redistribute it and/or         *
 * modify it under the terms of EITHER:                                  *
 *   (1) The GNU Lesser General Public License as published by the Free  *
 *       Software Foundation; either version 2.1 of the License, or (at  *
 *       your option) any later version. The text of the GNU Lesser      *
 *       General Public License is included with this library in the     *
 *       file LICENSE.TXT.                                               *
 *   (2) The BSD-style license that is included with this library in     *
 *       the file LICENSE-BSD.TXT.                                       *
 *                                                                       *
 * This library is distributed in the hope that it will be useful,       *
 * but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the files    *
 * LICENSE.TXT and LICENSE-BSD.TXT for more details.                     *
 *                                                                       *
 *************************************************************************/

/*
 * Renders the figures of the ODE manual (docs/manual) into docs/images.
 *
 * Each figure is a small scene built from real ODE bodies, joints and geoms.
 * The anchors, axes and contact points shown are read back from ODE, so the
 * pictures follow the API. The scene is drawn with drawstuff, captured with
 * glReadPixels and written as an SVG file: the rendering is embedded as a PNG
 * image and the labels and arrows are added on top as SVG text and lines, so
 * they stay sharp and searchable.
 *
 * Build it with the CMake option ODE_DOC_FIGURES, run it, and it opens a
 * window, renders every figure and exits. Pass an output directory as the
 * last argument to write somewhere other than docs/images.
 */

#ifdef _WIN32
#include <windows.h>
#endif
#ifdef __APPLE__
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif

#include <ode/ode.h>
#include <drawstuff/drawstuff.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#ifndef DRAWSTUFF_TEXTURE_PATH
#define DRAWSTUFF_TEXTURE_PATH "../../drawstuff/textures"
#endif
#ifndef ODE_FIGURES_OUTPUT_DIR
#define ODE_FIGURES_OUTPUT_DIR "."
#endif

namespace {

// The scene is rendered at twice the output size and scaled down, which
// smooths the edges.
const int SUPERSAMPLE = 2;
const int OUT_WIDTH = 600;
const int OUT_HEIGHT = 360;
const int WINDOW_WIDTH = OUT_WIDTH * SUPERSAMPLE;
const int WINDOW_HEIGHT = OUT_HEIGHT * SUPERSAMPLE;

// Direction towards the main light, in world coordinates: above the camera's
// left shoulder, so that the faces the camera sees are lit. The shadows are
// projected along it.
const float LIGHT[3] = { -0.6f, -1.0f, 1.6f };
// A weaker fill light from the right.
const float FILL[3] = { 1.0f, -0.3f, 0.5f };

const float BACKGROUND[3] = { 0.95f, 0.95f, 0.94f };
const float SHADOW = 0.83f;

const double PI = 3.14159265358979323846;

//****************************************************************************
// Small vector helpers, in double whatever the precision of dReal.

struct Vec
{
    double x, y, z;
    Vec(): x(0), y(0), z(0) {}
    Vec(double x_, double y_, double z_): x(x_), y(y_), z(z_) {}
    explicit Vec(const dReal *v): x(v[0]), y(v[1]), z(v[2]) {}
};

Vec operator+(const Vec &a, const Vec &b) { return Vec(a.x + b.x, a.y + b.y, a.z + b.z); }
Vec operator-(const Vec &a, const Vec &b) { return Vec(a.x - b.x, a.y - b.y, a.z - b.z); }
Vec operator*(const Vec &a, double s) { return Vec(a.x * s, a.y * s, a.z * s); }
double dot(const Vec &a, const Vec &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec cross(const Vec &a, const Vec &b)
{
    return Vec(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
double length(const Vec &a) { return std::sqrt(dot(a, a)); }
Vec normalized(const Vec &a) { return a * (1.0 / length(a)); }

// A rotation matrix in ODE's layout: 3 rows of 4, the 4th column unused.
struct Rot
{
    double m[12];
    Rot() { std::memset(m, 0, sizeof(m)); m[0] = m[5] = m[10] = 1; }
    explicit Rot(const dReal *R) { for (int i = 0; i < 12; ++i) m[i] = R[i]; }
    Vec column(int c) const { return Vec(m[c], m[4 + c], m[8 + c]); }
};

Vec operator*(const Rot &R, const Vec &v)
{
    return R.column(0) * v.x + R.column(1) * v.y + R.column(2) * v.z;
}

// The rotation whose columns, the local axes in world coordinates, are x, y
// and z.
Rot rotationFromColumns(const Vec &x, const Vec &y, const Vec &z)
{
    Rot r;
    r.m[0] = x.x; r.m[1] = y.x; r.m[2] = z.x;
    r.m[4] = x.y; r.m[5] = y.y; r.m[6] = z.y;
    r.m[8] = x.z; r.m[9] = y.z; r.m[10] = z.z;
    return r;
}

// A rotation whose local z axis points along dir (drawstuff draws cylinders
// and capsules along their local z axis).
Rot rotationFromZ(const Vec &dir)
{
    Vec z = normalized(dir);
    Vec helper = std::fabs(z.z) < 0.9 ? Vec(0, 0, 1) : Vec(1, 0, 0);
    Vec x = normalized(cross(helper, z));
    Vec y = cross(z, x);
    return rotationFromColumns(x, y, z);
}

Rot rotationFromAxisAngle(const Vec &axis, double angle)
{
    dMatrix3 R;
    dRFromAxisAndAngle(R, axis.x, axis.y, axis.z, angle);
    return Rot(R);
}

//****************************************************************************
// Scene description

struct Color
{
    float r, g, b, a;
};

const Color BODY1 = { 0.96f, 0.78f, 0.36f, 1.0f };
const Color BODY2 = { 0.56f, 0.68f, 0.96f, 1.0f };
const Color METAL = { 0.78f, 0.78f, 0.80f, 1.0f };
const Color DARK = { 0.30f, 0.30f, 0.32f, 1.0f };

struct Shape
{
    enum Kind { BOX, SPHERE, CYLINDER, CAPSULE } kind;
    Vec pos;
    Rot R;
    Vec sides;          // box
    double radius;      // sphere, cylinder, capsule
    double len;         // cylinder, capsule
    Color color;
};

// Annotations are drawn in SVG over the rendering, in output pixels.
struct Arrow
{
    Vec from, to;       // world coordinates
    std::string label;  // shown past the tip, or before the tail if atTail
    std::string color;
    bool atTail;
};

struct Callout
{
    Vec target;         // world point the leader line points to
    double dx, dy;      // label position relative to the target, in pixels
    std::string label;
};

struct Label
{
    Vec at;             // world point the label is centred on
    double dx, dy;
    std::string label;
};

struct Scene
{
    std::vector<Shape> shapes;
    std::vector<Arrow> arrows;
    std::vector<Callout> callouts;
    std::vector<Label> labels;
    Vec eye, target;    // camera
    int cropTop, cropHeight;    // rows of the output image to keep
};

void addBox(Scene &s, const Vec &pos, const Rot &R, const Vec &sides, const Color &c)
{
    Shape sh;
    sh.kind = Shape::BOX;
    sh.pos = pos;
    sh.R = R;
    sh.sides = sides;
    sh.radius = sh.len = 0;
    sh.color = c;
    s.shapes.push_back(sh);
}

void addSphere(Scene &s, const Vec &pos, double radius, const Color &c)
{
    Shape sh;
    sh.kind = Shape::SPHERE;
    sh.pos = pos;
    sh.radius = radius;
    sh.len = 0;
    sh.color = c;
    s.shapes.push_back(sh);
}

// A cylinder (or capsule) between two points.
void addRod(Scene &s, const Vec &a, const Vec &b, double radius, const Color &c, bool capsule = false)
{
    Shape sh;
    sh.kind = capsule ? Shape::CAPSULE : Shape::CYLINDER;
    sh.pos = (a + b) * 0.5;
    sh.R = rotationFromZ(b - a);
    sh.radius = radius;
    sh.len = length(b - a);
    sh.color = c;
    s.shapes.push_back(sh);
}

// The box of a body, read back from ODE.
void addBodyBox(Scene &s, dBodyID b, const Vec &sides, const Color &c)
{
    addBox(s, Vec(dBodyGetPosition(b)), Rot(dBodyGetRotation(b)), sides, c);
}

const char *const AXIS_COLOR = "#b03a2e";

void addArrow(Scene &s, const Vec &from, const Vec &dir, double len, const std::string &label,
    const std::string &color = AXIS_COLOR, bool atTail = false)
{
    Arrow a;
    a.from = from;
    a.to = from + normalized(dir) * len;
    a.label = label;
    a.color = color;
    a.atTail = atTail;
    s.arrows.push_back(a);
}

void addCallout(Scene &s, const Vec &target, double dx, double dy, const std::string &label)
{
    Callout c = { target, dx, dy, label };
    s.callouts.push_back(c);
}

void addLabel(Scene &s, const Vec &at, double dx, double dy, const std::string &label)
{
    Label l = { at, dx, dy, label };
    s.labels.push_back(l);
}

//****************************************************************************
// The figures. Each builds its ODE objects in a fresh world, reads back what
// it shows, and fills in a Scene.

dWorldID world = 0;

dBodyID makeBody(const Vec &pos, const Rot &R = Rot())
{
    dBodyID b = dBodyCreate(world);
    dBodySetPosition(b, pos.x, pos.y, pos.z);
    dMatrix3 m;
    for (int i = 0; i < 12; ++i) m[i] = R.m[i];
    dBodySetRotation(b, m);
    return b;
}

// Places the camera looking at target from the given distance, azimuth
// (degrees, around z from the x axis) and elevation (degrees above the ground).
// The default azimuth looks from the front left, where the main light is, so
// that axes along y don't point straight at the viewer.
void view(Scene &s, const Vec &target, double distance, double azimuth = -118, double elevation = 30)
{
    double a = azimuth * PI / 180, e = elevation * PI / 180;
    s.target = target;
    s.eye = target + Vec(std::cos(a) * std::cos(e), std::sin(a) * std::cos(e), std::sin(e)) * distance;
}

void figBody(Scene &s)
{
    dBodyID b1 = makeBody(Vec(-0.5, 0, 0.55), rotationFromAxisAngle(Vec(0.2, 0.3, 1), -0.7));
    dBodyID b2 = makeBody(Vec(0.5, 0.05, 0.6), rotationFromAxisAngle(Vec(1, 0.6, 0.4), 0.9));
    const Vec sides(0.42, 0.36, 0.3);
    dBodyID bodies[2] = { b1, b2 };
    const Color colors[2] = { { 0.96f, 0.78f, 0.36f, 0.45f }, { 0.56f, 0.68f, 0.96f, 0.45f } };
    const char *names[3] = { "x", "y", "z" };
    const char *axisColors[3] = { "#c0392b", "#1e8449", "#2457a6" };
    for (int i = 0; i < 2; ++i) {
        Vec p(dBodyGetPosition(bodies[i]));
        Rot R(dBodyGetRotation(bodies[i]));
        addSphere(s, p, 0.025, DARK);
        addBodyBox(s, bodies[i], sides, colors[i]);
        for (int a = 0; a < 3; ++a)
            addArrow(s, p, R.column(a), 0.36, names[a], axisColors[a]);
    }
    addLabel(s, Vec(-0.5, 0, 0.55), 0, 95, "Body 1");
    addLabel(s, Vec(0.5, 0.05, 0.6), 0, 105, "Body 2");
    view(s, Vec(0, 0, 0.5), 2.0);
}

// The three pairs of bodies of figJointTypes(), and the ball, hinge and
// slider figures, share these pieces.
void ballPieces(Scene &s, dBodyID b1, dBodyID b2, const Vec &anchor1, const Vec &anchor2)
{
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    addRod(s, Vec(dBodyGetPosition(b1)), anchor1, 0.022, BODY1);
    addRod(s, Vec(dBodyGetPosition(b2)), anchor2, 0.022, BODY2);
    addSphere(s, anchor2, 0.05, METAL);
}

// A hinge leaf: a plate from the center of a body to the axis through anchor.
void addLeaf(Scene &s, dBodyID b, const Vec &anchor, const Vec &axis, const Color &c)
{
    Vec p(dBodyGetPosition(b));
    Vec toAxis = anchor - p;
    toAxis = toAxis - axis * dot(toAxis, axis);
    Vec mid = p + toAxis * 0.5 + axis * dot(anchor - p, axis);
    Vec x = normalized(toAxis);
    addBox(s, mid, rotationFromColumns(x, cross(axis, x), axis), Vec(length(toAxis), 0.012, 0.15), c);
}

void hingePieces(Scene &s, dBodyID b1, dBodyID b2, const Vec &anchor, const Vec &axis)
{
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    // A leaf from each body to the axis, then the barrel along the axis.
    addLeaf(s, b1, anchor, axis, BODY1);
    addLeaf(s, b2, anchor, axis, BODY2);
    addRod(s, anchor - axis * 0.1, anchor + axis * 0.1, 0.03, METAL);
}

void sliderPieces(Scene &s, dBodyID b1, dBodyID b2, const Vec &axis)
{
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    Vec p1(dBodyGetPosition(b1)), p2(dBodyGetPosition(b2));
    // A rod fixed to body 1 slides in a sleeve fixed to body 2.
    addRod(s, p1, p1 + axis * (dot(p2 - p1, axis) * 0.8), 0.025, BODY1);
    addRod(s, p2 - axis * (dot(p2 - p1, axis) * 0.55), p2, 0.05, BODY2);
}

void figJointTypes(Scene &s)
{
    const double z = 0.4;
    const double gap = 0.36;
    {
        const double cx = -1.25;
        dBodyID b1 = makeBody(Vec(cx - gap, 0, z));
        dBodyID b2 = makeBody(Vec(cx + gap, 0, z));
        dJointID j = dJointCreateBall(world, 0);
        dJointAttach(j, b1, b2);
        dJointSetBallAnchor(j, cx, 0, z);
        dVector3 a1, a2;
        dJointGetBallAnchor(j, a1);
        dJointGetBallAnchor2(j, a2);
        ballPieces(s, b1, b2, Vec(a1), Vec(a2));
        addLabel(s, Vec(cx, 0, z), 0, 70, "Ball and socket");
    }
    {
        const double cx = 0;
        dBodyID b1 = makeBody(Vec(cx - gap, 0, z));
        dBodyID b2 = makeBody(Vec(cx + gap, 0, z));
        dJointID j = dJointCreateHinge(world, 0);
        dJointAttach(j, b1, b2);
        dJointSetHingeAnchor(j, cx, 0, z);
        dJointSetHingeAxis(j, 0, 0, 1);
        dVector3 a, ax;
        dJointGetHingeAnchor(j, a);
        dJointGetHingeAxis(j, ax);
        hingePieces(s, b1, b2, Vec(a), Vec(ax));
        addLabel(s, Vec(cx, 0, z), 0, 70, "Hinge");
    }
    {
        const double cx = 1.25;
        dBodyID b1 = makeBody(Vec(cx - gap, 0, z));
        dBodyID b2 = makeBody(Vec(cx + gap, 0, z));
        dJointID j = dJointCreateSlider(world, 0);
        dJointAttach(j, b1, b2);
        dJointSetSliderAxis(j, 1, 0, 0);
        dVector3 ax;
        dJointGetSliderAxis(j, ax);
        sliderPieces(s, b1, b2, Vec(ax));
        addLabel(s, Vec(cx, 0, z), 0, 70, "Slider");
    }
    view(s, Vec(0, 0, 0.32), 2.9, -100, 26);
    s.cropTop = 70;
    s.cropHeight = 230;
}

void figJointError(Scene &s)
{
    dBodyID b1 = makeBody(Vec(-0.42, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.42, 0, 0.45));
    dJointID j = dJointCreateBall(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetBallAnchor(j, 0, 0, 0.45);
    // Move body 2 away, as numerical drift would: the joint's two anchors no
    // longer coincide.
    dBodySetPosition(b2, 0.5, 0.06, 0.62);
    dMatrix3 R;
    dRFromAxisAndAngle(R, 0, 1, 0.3, -0.5);
    dBodySetRotation(b2, R);
    dVector3 a1, a2;
    dJointGetBallAnchor(j, a1);
    dJointGetBallAnchor2(j, a2);
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    addRod(s, Vec(dBodyGetPosition(b1)), Vec(a1), 0.022, BODY1);
    addSphere(s, Vec(a1), 0.035, BODY1);
    addRod(s, Vec(dBodyGetPosition(b2)), Vec(a2), 0.022, BODY2);
    addSphere(s, Vec(a2), 0.05, METAL);
    addCallout(s, Vec(a1), -70, -95, "Anchor on body 1");
    addCallout(s, Vec(a2), 60, -95, "Anchor on body 2");
    view(s, Vec(0.03, 0, 0.5), 1.55);
}

void figBall(Scene &s)
{
    dBodyID b1 = makeBody(Vec(-0.42, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.4, 0.05, 0.55), rotationFromAxisAngle(Vec(0, 1, 1), 0.4));
    dJointID j = dJointCreateBall(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetBallAnchor(j, 0, 0, 0.45);
    dVector3 a1, a2;
    dJointGetBallAnchor(j, a1);
    dJointGetBallAnchor2(j, a2);
    ballPieces(s, b1, b2, Vec(a1), Vec(a2));
    addCallout(s, Vec(a1), 0, -110, "Anchor");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 75, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 0, 80, "Body 2");
    view(s, Vec(0, 0, 0.45), 1.6);
}

void figHinge(Scene &s)
{
    const Vec anchor(0, 0, 0.45);
    dBodyID b1 = makeBody(Vec(-0.42, 0, 0.45));
    // Body 2 is turned about the hinge axis.
    Rot turn = rotationFromAxisAngle(Vec(0, 0, 1), -0.45);
    Vec arm = Vec(0.42, 0, 0);
    Vec p2 = anchor + Vec(turn.m[0] * arm.x, turn.m[4] * arm.x, turn.m[8] * arm.x);
    dBodyID b2 = makeBody(p2, turn);
    dJointID j = dJointCreateHinge(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetHingeAnchor(j, anchor.x, anchor.y, anchor.z);
    dJointSetHingeAxis(j, 0, 0, 1);
    dVector3 a, ax;
    dJointGetHingeAnchor(j, a);
    dJointGetHingeAxis(j, ax);
    hingePieces(s, b1, b2, Vec(a), Vec(ax));
    addArrow(s, Vec(a) + Vec(ax) * 0.1, Vec(ax), 0.32, "Axis");
    addCallout(s, Vec(a), 40, 90, "Anchor");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 10, 80, "Body 2");
    view(s, Vec(0.03, 0, 0.47), 1.55);
}

void figSlider(Scene &s)
{
    dBodyID b1 = makeBody(Vec(-0.45, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.45, 0, 0.45));
    dJointID j = dJointCreateSlider(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetSliderAxis(j, 1, 0, 0);
    dVector3 ax;
    dJointGetSliderAxis(j, ax);
    sliderPieces(s, b1, b2, Vec(ax));
    addArrow(s, Vec(-0.2, 0, 0.68), Vec(ax), 0.4, "Axis");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 0, 80, "Body 2");
    view(s, Vec(0, 0, 0.45), 1.55);
}

// A universal cross: a short rod along each axis.
void crossPieces(Scene &s, const Vec &anchor, const Vec &axis1, const Vec &axis2)
{
    addRod(s, anchor - axis1 * 0.09, anchor + axis1 * 0.09, 0.022, METAL);
    addRod(s, anchor - axis2 * 0.09, anchor + axis2 * 0.09, 0.022, METAL);
}

void figUniversal(Scene &s)
{
    const Vec anchor(0, 0, 0.45);
    dBodyID b1 = makeBody(Vec(-0.42, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.4, 0.06, 0.5), rotationFromAxisAngle(Vec(0, 1, 0.5), -0.25));
    dJointID j = dJointCreateUniversal(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetUniversalAnchor(j, anchor.x, anchor.y, anchor.z);
    dJointSetUniversalAxis1(j, 0, 1, 0);
    dJointSetUniversalAxis2(j, 0, 0, 1);
    dVector3 a, ax1, ax2;
    dJointGetUniversalAnchor(j, a);
    dJointGetUniversalAxis1(j, ax1);
    dJointGetUniversalAxis2(j, ax2);
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    addRod(s, Vec(dBodyGetPosition(b1)), Vec(a) - Vec(0.02, 0, 0), 0.022, BODY1);
    addRod(s, Vec(dBodyGetPosition(b2)), Vec(a), 0.022, BODY2);
    crossPieces(s, Vec(a), Vec(ax1), Vec(ax2));
    addArrow(s, Vec(a) + Vec(ax1) * 0.09, Vec(ax1), 0.3, "Axis 1");
    addArrow(s, Vec(a) + Vec(ax2) * 0.09, Vec(ax2), 0.3, "Axis 2");
    addCallout(s, Vec(a), 45, 95, "Anchor");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 10, 80, "Body 2");
    view(s, Vec(0, 0, 0.47), 1.6);
}

void figHinge2(Scene &s)
{
    // A chassis (body 1) and a wheel (body 2): axis 1 steers, axis 2 spins.
    const Vec anchor(0.3, 0, 0.25);
    dBodyID chassis = makeBody(Vec(-0.25, 0, 0.55));
    dBodyID wheel = makeBody(anchor, rotationFromZ(Vec(0, 1, 0)));
    dJointID j = dJointCreateHinge2(world, 0);
    dJointAttach(j, chassis, wheel);
    dJointSetHinge2Anchor(j, anchor.x, anchor.y, anchor.z);
    const dReal axis1[3] = { 0, 0, 1 };
    const dReal axis2[3] = { 0, 1, 0 };
    dJointSetHinge2Axes(j, axis1, axis2);
    dVector3 a, ax1, ax2;
    dJointGetHinge2Anchor(j, a);
    dJointGetHinge2Axis1(j, ax1);
    dJointGetHinge2Axis2(j, ax2);
    addBodyBox(s, chassis, Vec(0.6, 0.32, 0.14), BODY1);
    Shape w;
    w.kind = Shape::CYLINDER;
    w.pos = Vec(dBodyGetPosition(wheel));
    w.R = Rot(dBodyGetRotation(wheel));
    w.radius = 0.2;
    w.len = 0.09;
    w.color = BODY2;
    s.shapes.push_back(w);
    // The strut that carries the steering axis down to the wheel hub.
    addRod(s, Vec(0.3, -0.12, 0.55), Vec(0.3, -0.12, 0.25), 0.02, METAL);
    addRod(s, Vec(0.0, -0.12, 0.55), Vec(0.3, -0.12, 0.55), 0.02, METAL);
    addRod(s, Vec(0.3, -0.12, 0.25), Vec(0.3, -0.03, 0.25), 0.02, METAL);
    addArrow(s, Vec(a) + Vec(ax1) * 0.32, Vec(ax1), 0.3, "Axis 1");
    addArrow(s, Vec(a) + Vec(ax2) * 0.06, Vec(ax2), 0.36, "Axis 2");
    addCallout(s, Vec(a), 95, 40, "Anchor");
    addLabel(s, Vec(dBodyGetPosition(chassis)), 0, -40, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(wheel)), 0, 90, "Body 2");
    view(s, Vec(0.0, 0, 0.38), 1.6, -40, 26);
}

void figPR(Scene &s)
{
    // Body 1 carries a rail along axis 1 (prismatic). A carriage slides on it
    // and holds the pin of the rotoide articulation, along axis 2, which
    // body 2 turns about.
    const Vec anchor(0.12, 0, 0.45);
    dBodyID b1 = makeBody(Vec(-0.5, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.5, 0.1, 0.45), rotationFromAxisAngle(Vec(0, 0, 1), 0.35));
    dJointID j = dJointCreatePR(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetPRAnchor(j, anchor.x, anchor.y, anchor.z);
    dJointSetPRAxis1(j, 1, 0, 0);
    dJointSetPRAxis2(j, 0, 0, 1);
    dVector3 a, ax1, ax2;
    dJointGetPRAnchor(j, a);
    dJointGetPRAxis1(j, ax1);
    dJointGetPRAxis2(j, ax2);
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    addRod(s, Vec(dBodyGetPosition(b1)), Vec(a) + Vec(ax1) * 0.02, 0.022, BODY1);
    addBox(s, Vec(a) - Vec(ax1) * 0.06, Rot(), Vec(0.12, 0.1, 0.09), METAL);
    addRod(s, Vec(a) - Vec(ax2) * 0.11, Vec(a) + Vec(ax2) * 0.11, 0.03, METAL);
    addRod(s, Vec(a), Vec(dBodyGetPosition(b2)), 0.02, BODY2);
    addArrow(s, Vec(-0.45, -0.15, 0.8), Vec(ax1), 0.36, "Axis 1 (prismatic)", AXIS_COLOR, true);
    addArrow(s, Vec(a) + Vec(ax2) * 0.11, Vec(ax2), 0.3, "Axis 2 (rotoide)");
    addCallout(s, Vec(a), 30, 95, "Anchor");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 0, 80, "Body 2");
    view(s, Vec(0, 0, 0.5), 1.75);
}

void figPU(Scene &s)
{
    // Body 1 carries a rail along the prismatic axis; the carriage that slides
    // on it holds a universal cross whose other side is body 2.
    const Vec anchor(0.12, 0, 0.45);
    dBodyID b1 = makeBody(Vec(-0.5, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.48, 0.05, 0.5), rotationFromAxisAngle(Vec(0, 1, 0.5), -0.3));
    dJointID j = dJointCreatePU(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetPUAnchor(j, anchor.x, anchor.y, anchor.z);
    dJointSetPUAxis1(j, 0, 0, 1);
    dJointSetPUAxis2(j, 0, 1, 0);
    dJointSetPUAxisP(j, 1, 0, 0);
    dVector3 a, ax1, ax2, axP;
    dJointGetPUAnchor(j, a);
    dJointGetPUAxis1(j, ax1);
    dJointGetPUAxis2(j, ax2);
    dJointGetPUAxisP(j, axP);
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    addRod(s, Vec(dBodyGetPosition(b1)), Vec(a) - Vec(axP) * 0.05, 0.022, BODY1);
    addBox(s, Vec(a) - Vec(axP) * 0.12, Rot(), Vec(0.12, 0.1, 0.09), METAL);
    crossPieces(s, Vec(a), Vec(ax1), Vec(ax2));
    addRod(s, Vec(a), Vec(dBodyGetPosition(b2)), 0.02, BODY2);
    addArrow(s, Vec(-0.62, -0.15, 0.74), Vec(axP), 0.32, "Axis P (prismatic)", AXIS_COLOR, true);
    addArrow(s, Vec(a) + Vec(ax1) * 0.09, Vec(ax1), 0.3, "Axis 1");
    addArrow(s, Vec(a) + Vec(ax2) * 0.09, Vec(ax2), 0.28, "Axis 2");
    addCallout(s, Vec(a), -40, 90, "Anchor");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 10, 80, "Body 2");
    view(s, Vec(0, 0, 0.5), 1.75);
}

void figPiston(Scene &s)
{
    // Like the slider, but the rod may also turn in its sleeve.
    dBodyID b1 = makeBody(Vec(-0.45, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.45, 0, 0.45), rotationFromAxisAngle(Vec(1, 0, 0), 0.5));
    dJointID j = dJointCreatePiston(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetPistonAnchor(j, -0.05, 0, 0.45);
    dJointSetPistonAxis(j, 1, 0, 0);
    dVector3 a, ax;
    dJointGetPistonAnchor(j, a);
    dJointGetPistonAxis(j, ax);
    sliderPieces(s, b1, b2, Vec(ax));
    addArrow(s, Vec(-0.2, 0, 0.68), Vec(ax), 0.4, "Axis");
    addCallout(s, Vec(a), -30, 90, "Anchor");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 0, 80, "Body 2");
    view(s, Vec(0, 0, 0.45), 1.55);
}

void figContact(Scene &s)
{
    // A sphere resting on a slab. The contact point and normal come from
    // dCollide; the friction directions are the two directions that span the
    // contact plane (see dPlaneSpace).
    dSpaceID space = dSimpleSpaceCreate(0);
    const double slabTop = 0.3;
    dGeomID slab = dCreateBox(space, 1.2, 0.8, 0.1);
    dGeomSetPosition(slab, 0, 0, slabTop - 0.05);
    dGeomID ball = dCreateSphere(space, 0.22);
    dGeomSetPosition(ball, 0, 0, slabTop + 0.22 - 0.005);
    dContactGeom c;
    int n = dCollide(ball, slab, 1, &c, sizeof(c));
    if (n < 1) dsError("figContact: no contact");
    Vec normal(c.normal);
    if (normal.z < 0) normal = normal * -1.0;   // draw it pointing out of the slab
    dVector3 fdir1, fdir2, nrm = { normal.x, normal.y, normal.z, 0 };
    dPlaneSpace(nrm, fdir1, fdir2);
    addBox(s, Vec(dGeomGetPosition(slab)), Rot(), Vec(1.2, 0.8, 0.1), BODY2);
    addSphere(s, Vec(dGeomGetPosition(ball)), 0.22, BODY1);
    Vec p(c.pos);
    addArrow(s, p, normal, 0.62, "Normal");
    addArrow(s, p, Vec(fdir1), 0.42, "Friction direction 1");
    addArrow(s, p, Vec(fdir2), 0.42, "Friction direction 2");
    addCallout(s, p, -110, 55, "Contact point");
    dGeomDestroy(ball);
    dGeomDestroy(slab);
    dSpaceDestroy(space);
    view(s, Vec(0.05, 0, 0.36), 1.65, -120, 32);
}

void figAMotor(Scene &s)
{
    // An angular motor with three axes in user mode, alongside a ball joint.
    const Vec anchor(0, 0, 0.45);
    dBodyID b1 = makeBody(Vec(-0.42, 0, 0.45));
    dBodyID b2 = makeBody(Vec(0.4, 0.05, 0.5), rotationFromAxisAngle(Vec(0, 1, 1), 0.3));
    dJointID ball = dJointCreateBall(world, 0);
    dJointAttach(ball, b1, b2);
    dJointSetBallAnchor(ball, anchor.x, anchor.y, anchor.z);
    dJointID m = dJointCreateAMotor(world, 0);
    dJointAttach(m, b1, b2);
    dJointSetAMotorMode(m, dAMotorUser);
    dJointSetAMotorNumAxes(m, 3);
    dJointSetAMotorAxis(m, 0, 1, 1, 0, 0);
    dJointSetAMotorAxis(m, 1, 0, 0, 1, 0);
    dJointSetAMotorAxis(m, 2, 2, 0, 0, 1);
    dVector3 ax[3];
    for (int i = 0; i < 3; ++i) dJointGetAMotorAxis(m, i, ax[i]);
    dVector3 a1, a2;
    dJointGetBallAnchor(ball, a1);
    dJointGetBallAnchor2(ball, a2);
    ballPieces(s, b1, b2, Vec(a1), Vec(a2));
    addArrow(s, Vec(a1) + Vec(ax[0]) * 0.06, Vec(ax[0]), 0.42, "Axis 0");
    addArrow(s, Vec(a1) + Vec(ax[1]) * 0.06, Vec(ax[1]), 0.38, "Axis 1");
    addArrow(s, Vec(a1) + Vec(ax[2]) * 0.06, Vec(ax[2]), 0.34, "Axis 2");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 10, 80, "Body 2");
    view(s, Vec(0, 0, 0.5), 1.6);
}

void figFixed(Scene &s)
{
    // A post (body 2) bolted to a base (body 1) through a flange.
    // dJointSetFixed() records the post's pose relative to the base as the one
    // to keep.
    Rot yaw = rotationFromAxisAngle(Vec(0, 0, 1), 0.5);
    dBodyID b1 = makeBody(Vec(0, 0, 0.12));
    dBodyID b2 = makeBody(Vec(0.05, 0.02, 0.5), yaw);
    dJointID j = dJointCreateFixed(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetFixed(j);
    addBodyBox(s, b1, Vec(0.7, 0.45, 0.16), BODY1);
    addBodyBox(s, b2, Vec(0.12, 0.12, 0.56), BODY2);
    const Vec flange(0.05, 0.02, 0.21);
    addBox(s, flange, yaw, Vec(0.26, 0.26, 0.02), METAL);
    for (int i = 0; i < 4; ++i)
        addSphere(s, flange + yaw * Vec((i & 1) ? 0.095 : -0.095, (i & 2) ? 0.095 : -0.095, 0.012), 0.016, DARK);
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 75, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)) + Vec(0, 0, 0.2), 55, 0, "Body 2");
    view(s, Vec(0, 0, 0.38), 1.5);
}

void figLMotor(Scene &s)
{
    // A platform driven along the world axes: the motor joins it to the
    // static environment, and its axes are fixed to the world (rel = 0).
    dBodyID b = makeBody(Vec(0, 0, 0.45), rotationFromAxisAngle(Vec(0, 0, 1), 0.45));
    dJointID m = dJointCreateLMotor(world, 0);
    dJointAttach(m, b, 0);
    dJointSetLMotorNumAxes(m, 3);
    dJointSetLMotorAxis(m, 0, 0, 1, 0, 0);
    dJointSetLMotorAxis(m, 1, 0, 0, 1, 0);
    dJointSetLMotorAxis(m, 2, 0, 0, 0, 1);
    dVector3 ax[3];
    for (int i = 0; i < 3; ++i) dJointGetLMotorAxis(m, i, ax[i]);
    Vec p(dBodyGetPosition(b));
    addBodyBox(s, b, Vec(0.7, 0.45, 0.06), BODY1);
    addArrow(s, p, Vec(ax[0]), 0.5, "Axis 0");
    addArrow(s, p, Vec(ax[1]), 0.45, "Axis 1");
    addArrow(s, p, Vec(ax[2]), 0.35, "Axis 2");
    addCallout(s, p, -70, 75, "Center of mass");
    addLabel(s, p + Vec(0.25, -0.3, 0), 0, 60, "Body 1");
    view(s, Vec(0.05, 0.05, 0.47), 1.35);
}

void figPlane2D(Scene &s)
{
    // A puck and a block held in the plane z = 0, one plane-2D joint each.
    // Each keeps its translations along X and Y and its rotation about Z.
    dBodyID puck = makeBody(Vec(-0.3, 0.1, 0));
    dBodyID block = makeBody(Vec(0.4, -0.25, 0), rotationFromAxisAngle(Vec(0, 0, 1), 0.6));
    dBodyID bodies[2] = { puck, block };
    for (int i = 0; i < 2; ++i) {
        dJointID j = dJointCreatePlane2D(world, 0);
        dJointAttach(j, bodies[i], 0);
    }
    Vec p(dBodyGetPosition(puck));
    addRod(s, p - Vec(0, 0, 0.04), p + Vec(0, 0, 0.04), 0.13, BODY1);
    addBodyBox(s, block, Vec(0.34, 0.18, 0.08), BODY2);
    const Color plane = { 0.70f, 0.78f, 0.86f, 0.45f };
    addBox(s, Vec(0, 0, 0), Rot(), Vec(1.6, 1.1, 0.004), plane);
    addArrow(s, p, Vec(1, 0, 0), 0.4, "X");
    addArrow(s, p, Vec(0, 1, 0), 0.4, "Y");
    addArrow(s, p + Vec(0, 0, 0.04), Vec(0, 0, 1), 0.3, "Rotation about Z");
    addLabel(s, Vec(-0.45, -0.5, 0), 0, 0, "Plane z = 0");
    addLabel(s, p, 0, 50, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(block)), 0, -28, "Body 2");
    // Seen from this side, the X, Y and Z arrows point in clearly different
    // directions on the page.
    view(s, Vec(0.02, 0, 0.05), 1.75, -150, 35);
}

// A rod drawn between the anchors of a double ball or double hinge joint:
// thin and translucent, since it isn't a body.
const Color VIRTUAL_ROD = { 0.45f, 0.45f, 0.48f, 0.55f };

void figDBall(Scene &s)
{
    // Each body carries one anchor; the joint keeps the distance between the
    // two, like a massless rod with a ball joint at each end.
    dBodyID b1 = makeBody(Vec(-0.5, 0, 0.42));
    dBodyID b2 = makeBody(Vec(0.5, 0.05, 0.55), rotationFromAxisAngle(Vec(0, 1, 1), 0.4));
    dJointID j = dJointCreateDBall(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetDBallAnchor1(j, -0.3, 0, 0.42);
    dJointSetDBallAnchor2(j, 0.3, 0.04, 0.52);
    dVector3 a1, a2;
    dJointGetDBallAnchor1(j, a1);
    dJointGetDBallAnchor2(j, a2);
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    addRod(s, Vec(dBodyGetPosition(b1)), Vec(a1), 0.022, BODY1);
    addRod(s, Vec(dBodyGetPosition(b2)), Vec(a2), 0.022, BODY2);
    addSphere(s, Vec(a1), 0.04, METAL);
    addSphere(s, Vec(a2), 0.04, METAL);
    addRod(s, Vec(a1), Vec(a2), 0.012, VIRTUAL_ROD);
    addCallout(s, Vec(a1), -20, -95, "Anchor 1");
    addCallout(s, Vec(a2), 20, -95, "Anchor 2");
    addLabel(s, (Vec(a1) + Vec(a2)) * 0.5, -5, -16, "Distance");
    addLabel(s, Vec(dBodyGetPosition(b1)), 0, 80, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 0, 80, "Body 2");
    view(s, Vec(0, 0, 0.47), 1.7);
}

void figDHinge(Scene &s)
{
    // Two hinges with parallel axes, one on each body, joined by a rod that
    // the joint stands for. Each body turns about the axis at its own anchor.
    const Vec anchor1(-0.22, 0, 0.45), anchor2(0.22, 0, 0.45);
    Rot turn1 = rotationFromAxisAngle(Vec(0, 0, 1), 0.35);
    Rot turn2 = rotationFromAxisAngle(Vec(0, 0, 1), -0.5);
    dBodyID b1 = makeBody(anchor1 + turn1 * Vec(-0.3, 0, 0), turn1);
    dBodyID b2 = makeBody(anchor2 + turn2 * Vec(0.3, 0, 0), turn2);
    dJointID j = dJointCreateDHinge(world, 0);
    dJointAttach(j, b1, b2);
    dJointSetDHingeAxis(j, 0, 0, 1);
    dJointSetDHingeAnchor1(j, anchor1.x, anchor1.y, anchor1.z);
    dJointSetDHingeAnchor2(j, anchor2.x, anchor2.y, anchor2.z);
    dVector3 axis, a1, a2;
    dJointGetDHingeAxis(j, axis);
    dJointGetDHingeAnchor1(j, a1);
    dJointGetDHingeAnchor2(j, a2);
    Vec ax(axis), p1(a1), p2(a2);
    addBodyBox(s, b1, Vec(0.25, 0.25, 0.25), BODY1);
    addBodyBox(s, b2, Vec(0.25, 0.25, 0.25), BODY2);
    addLeaf(s, b1, p1, ax, BODY1);
    addLeaf(s, b2, p2, ax, BODY2);
    addRod(s, p1 - ax * 0.1, p1 + ax * 0.1, 0.03, METAL);
    addRod(s, p2 - ax * 0.1, p2 + ax * 0.1, 0.03, METAL);
    addRod(s, p1, p2, 0.012, VIRTUAL_ROD);
    addArrow(s, p1 + ax * 0.1, ax, 0.3, "Axis");
    addArrow(s, p2 + ax * 0.1, ax, 0.3, "Axis");
    addCallout(s, p1, 15, 75, "Anchor 1");
    addCallout(s, p2, 15, 75, "Anchor 2");
    addLabel(s, Vec(dBodyGetPosition(b1)), -10, 85, "Body 1");
    addLabel(s, Vec(dBodyGetPosition(b2)), 30, 75, "Body 2");
    view(s, Vec(0, 0, 0.47), 1.7);
}

// A spur gear: a disc with teeth around its pitch circle, whose radius is
// given. One tooth points towards the given direction, turned by offset times
// the angle between two teeth.
void addGear(Scene &s, const Vec &center, const Vec &axis, double radius, int teeth, const Vec &towards,
    double offset, const Color &c)
{
    const double thickness = 0.06, depth = 0.05;
    const double width = 0.38 * 2 * PI * radius / teeth;
    addRod(s, center - axis * (thickness / 2), center + axis * (thickness / 2), radius - 0.025, c);
    Vec u = normalized(towards - axis * dot(towards, axis));
    Vec v = cross(axis, u);
    for (int i = 0; i < teeth; ++i) {
        double a = (i + offset) * 2 * PI / teeth;
        Vec radial = u * std::cos(a) + v * std::sin(a);
        addBox(s, center + radial * (radius - 0.005), rotationFromColumns(radial, cross(axis, radial), axis),
            Vec(depth, width, thickness), c);
    }
}

void figTransmission(Scene &s)
{
    // Two gears on parallel shafts, each held by a hinge to the static
    // environment. With a ratio of 2, the joint puts the contact point where
    // the first gear's radius is twice the second's. It computes the contact
    // point and the radii during the first step.
    dBodyID g1 = makeBody(Vec(-0.25, 0, 0.3));
    dBodyID g2 = makeBody(Vec(0.2, 0, 0.3));
    dBodyID gears[2] = { g1, g2 };
    for (int i = 0; i < 2; ++i) {
        Vec p(dBodyGetPosition(gears[i]));
        dJointID h = dJointCreateHinge(world, 0);
        dJointAttach(h, gears[i], 0);
        dJointSetHingeAnchor(h, p.x, p.y, p.z);
        dJointSetHingeAxis(h, 0, 0, 1);
    }
    dJointID j = dJointCreateTransmission(world, 0);
    dJointAttach(j, g1, g2);
    dJointSetTransmissionMode(j, dTransmissionParallelAxes);
    const dReal *c1 = dBodyGetPosition(g1), *c2 = dBodyGetPosition(g2);
    dJointSetTransmissionAnchor1(j, c1[0], c1[1], c1[2]);
    dJointSetTransmissionAnchor2(j, c2[0], c2[1], c2[2]);
    dJointSetTransmissionAxis(j, 0, 0, 1);
    dJointSetTransmissionRatio(j, 2);
    dWorldStep(world, 0.01);
    dVector3 a1, a2, axis, contact;
    dJointGetTransmissionAnchor1(j, a1);
    dJointGetTransmissionAnchor2(j, a2);
    dJointGetTransmissionAxis(j, axis);
    dJointGetTransmissionContactPoint1(j, contact);
    const double r1 = dJointGetTransmissionRadius1(j), r2 = dJointGetTransmissionRadius2(j);
    Vec ax(axis), p1(a1), p2(a2), c(contact);
    // The same tooth spacing on both gears, and a tooth of gear 1 in a gap of
    // gear 2 at the contact point.
    const int teeth1 = 24;
    addGear(s, p1, ax, r1, teeth1, c - p1, 0, BODY1);
    addGear(s, p2, ax, r2, (int)std::floor(teeth1 * r2 / r1 + 0.5), c - p2, 0.5, BODY2);
    addRod(s, Vec(p1.x, p1.y, 0), p1 + ax * 0.08, 0.025, METAL);
    addRod(s, Vec(p2.x, p2.y, 0), p2 + ax * 0.08, 0.025, METAL);
    addArrow(s, p1 + ax * 0.08, ax, 0.28, "Axis");
    addArrow(s, p2 + ax * 0.08, ax, 0.28, "Axis");
    addCallout(s, c, 10, 120, "Contact point");
    addLabel(s, p1, -40, 135, "Body 1");
    addLabel(s, p2, 45, 85, "Body 2");
    view(s, Vec(0, 0, 0.25), 1.25, -110, 40);
}

struct Figure
{
    const char *name;
    void (*build)(Scene &);
};

const Figure figures[] = {
    { "body", figBody },
    { "joint_types", figJointTypes },
    { "joint_error", figJointError },
    { "joint_ball", figBall },
    { "joint_hinge", figHinge },
    { "joint_slider", figSlider },
    { "joint_universal", figUniversal },
    { "joint_hinge2", figHinge2 },
    { "joint_pr", figPR },
    { "joint_pu", figPU },
    { "joint_piston", figPiston },
    { "joint_contact", figContact },
    { "joint_amotor", figAMotor },
    { "joint_fixed", figFixed },
    { "joint_lmotor", figLMotor },
    { "joint_plane2d", figPlane2D },
    { "joint_dball", figDBall },
    { "joint_dhinge", figDHinge },
    { "joint_transmission", figTransmission },
};
const int figureCount = sizeof(figures) / sizeof(figures[0]);

//****************************************************************************
// PNG output: a minimal encoder (fixed-Huffman deflate with LZ77 matching).

class BitWriter
{
public:
    std::vector<unsigned char> bytes;
    void put(unsigned bits, int n)
    {
        buffer |= bits << count;
        count += n;
        while (count >= 8) {
            bytes.push_back((unsigned char)(buffer & 0xff));
            buffer >>= 8;
            count -= 8;
        }
    }
    // Huffman codes are stored most significant bit first.
    void putReversed(unsigned code, int n)
    {
        unsigned r = 0;
        for (int i = 0; i < n; ++i) {
            r = (r << 1) | (code & 1);
            code >>= 1;
        }
        put(r, n);
    }
    void flush()
    {
        if (count > 0) bytes.push_back((unsigned char)(buffer & 0xff));
        buffer = 0;
        count = 0;
    }
private:
    unsigned buffer = 0;
    int count = 0;
};

void putLiteral(BitWriter &bw, int sym)
{
    if (sym < 144) bw.putReversed(0x30 + sym, 8);
    else if (sym < 256) bw.putReversed(0x190 + sym - 144, 9);
    else if (sym < 280) bw.putReversed(sym - 256, 7);
    else bw.putReversed(0xc0 + sym - 280, 8);
}

const int LENGTH_BASE[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59,
    67, 83, 99, 115, 131, 163, 195, 227, 258 };
const int LENGTH_EXTRA[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4,
    5, 5, 5, 5, 0 };
const int DIST_BASE[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513,
    769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577 };
const int DIST_EXTRA[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10,
    11, 11, 12, 12, 13, 13 };

void putMatch(BitWriter &bw, int len, int dist)
{
    int i = 28;
    while (LENGTH_BASE[i] > len) --i;
    putLiteral(bw, 257 + i);
    bw.put(len - LENGTH_BASE[i], LENGTH_EXTRA[i]);
    int d = 29;
    while (DIST_BASE[d] > dist) --d;
    bw.putReversed(d, 5);
    bw.put(dist - DIST_BASE[d], DIST_EXTRA[d]);
}

std::vector<unsigned char> zlibCompress(const std::vector<unsigned char> &data)
{
    const int WINDOW = 32768;
    const int HASH_BITS = 15;
    const int MAX_CHAIN = 128;
    const int n = (int)data.size();
    std::vector<int> head(1 << HASH_BITS, -1);
    std::vector<int> prev(WINDOW, -1);
    auto hashAt = [&](int i) {
        return ((data[i] << 10) ^ (data[i + 1] << 5) ^ data[i + 2]) & ((1 << HASH_BITS) - 1);
    };
    auto insert = [&](int i) {
        if (i + 2 >= n) return;
        int h = hashAt(i);
        prev[i & (WINDOW - 1)] = head[h];
        head[h] = i;
    };

    BitWriter bw;
    bw.bytes.push_back(0x78);   // deflate, 32K window
    bw.bytes.push_back(0x01);
    bw.put(1, 1);               // final block
    bw.put(1, 2);               // fixed Huffman codes
    int i = 0;
    while (i < n) {
        int bestLen = 0, bestDist = 0;
        if (i + 2 < n) {
            int j = head[hashAt(i)];
            int maxLen = n - i < 258 ? n - i : 258;
            for (int chain = 0; j >= 0 && i - j <= WINDOW && chain < MAX_CHAIN; ++chain) {
                int l = 0;
                while (l < maxLen && data[j + l] == data[i + l]) ++l;
                if (l > bestLen) {
                    bestLen = l;
                    bestDist = i - j;
                    if (l == maxLen) break;
                }
                int next = prev[j & (WINDOW - 1)];
                if (next >= j) break;   // the slot was reused by a newer position
                j = next;
            }
        }
        if (bestLen >= 3) {
            putMatch(bw, bestLen, bestDist);
            for (int k = 0; k < bestLen; ++k) insert(i + k);
            i += bestLen;
        }
        else {
            putLiteral(bw, data[i]);
            insert(i);
            ++i;
        }
    }
    putLiteral(bw, 256);        // end of block
    bw.flush();

    unsigned a = 1, b = 0;
    for (int k = 0; k < n; ++k) {
        a = (a + data[k]) % 65521;
        b = (b + a) % 65521;
    }
    unsigned adler = (b << 16) | a;
    for (int shift = 24; shift >= 0; shift -= 8) bw.bytes.push_back((unsigned char)(adler >> shift));
    return bw.bytes;
}

unsigned crc32(const unsigned char *p, size_t n, unsigned crc = 0)
{
    static unsigned table[256];
    static bool ready = false;
    if (!ready) {
        for (unsigned k = 0; k < 256; ++k) {
            unsigned c = k;
            for (int bit = 0; bit < 8; ++bit) c = (c & 1) ? 0xedb88320u ^ (c >> 1) : c >> 1;
            table[k] = c;
        }
        ready = true;
    }
    crc = ~crc;
    for (size_t k = 0; k < n; ++k) crc = table[(crc ^ p[k]) & 0xff] ^ (crc >> 8);
    return ~crc;
}

void putChunk(std::vector<unsigned char> &png, const char *type, const std::vector<unsigned char> &data)
{
    unsigned len = (unsigned)data.size();
    for (int shift = 24; shift >= 0; shift -= 8) png.push_back((unsigned char)(len >> shift));
    size_t start = png.size();
    png.insert(png.end(), type, type + 4);
    png.insert(png.end(), data.begin(), data.end());
    unsigned crc = crc32(&png[start], png.size() - start);
    for (int shift = 24; shift >= 0; shift -= 8) png.push_back((unsigned char)(crc >> shift));
}

int paeth(int a, int b, int c)
{
    int p = a + b - c;
    int pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
    if (pa <= pb && pa <= pc) return a;
    return pb <= pc ? b : c;
}

// rgb: top row first, 3 bytes per pixel.
std::vector<unsigned char> encodePNG(const std::vector<unsigned char> &rgb, int w, int h)
{
    const int stride = w * 3;
    std::vector<unsigned char> filtered;
    filtered.reserve((size_t)(stride + 1) * h);
    std::vector<unsigned char> zero(stride, 0), candidate(stride), best(stride);
    for (int y = 0; y < h; ++y) {
        const unsigned char *row = &rgb[(size_t)y * stride];
        const unsigned char *up = y > 0 ? &rgb[(size_t)(y - 1) * stride] : &zero[0];
        long bestScore = -1;
        int bestType = 0;
        for (int type = 0; type < 5; ++type) {
            long score = 0;
            for (int x = 0; x < stride; ++x) {
                int left = x >= 3 ? row[x - 3] : 0;
                int upLeft = x >= 3 ? up[x - 3] : 0;
                int predictor = 0;
                switch (type) {
                case 1: predictor = left; break;
                case 2: predictor = up[x]; break;
                case 3: predictor = (left + up[x]) / 2; break;
                case 4: predictor = paeth(left, up[x], upLeft); break;
                }
                unsigned char v = (unsigned char)(row[x] - predictor);
                candidate[x] = v;
                score += v < 128 ? v : 256 - v;
            }
            if (bestScore < 0 || score < bestScore) {
                bestScore = score;
                bestType = type;
                best.swap(candidate);
            }
        }
        filtered.push_back((unsigned char)bestType);
        filtered.insert(filtered.end(), best.begin(), best.end());
    }

    std::vector<unsigned char> png = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n' };
    std::vector<unsigned char> ihdr;
    for (int v : { w, h })
        for (int shift = 24; shift >= 0; shift -= 8) ihdr.push_back((unsigned char)(v >> shift));
    ihdr.push_back(8);  // bit depth
    ihdr.push_back(2);  // RGB
    ihdr.push_back(0);
    ihdr.push_back(0);
    ihdr.push_back(0);
    putChunk(png, "IHDR", ihdr);
    putChunk(png, "IDAT", zlibCompress(filtered));
    putChunk(png, "IEND", std::vector<unsigned char>());
    return png;
}

std::string base64(const std::vector<unsigned char> &data)
{
    static const char chars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    size_t i = 0;
    for (; i + 2 < data.size(); i += 3) {
        unsigned v = (data[i] << 16) | (data[i + 1] << 8) | data[i + 2];
        out += chars[(v >> 18) & 63];
        out += chars[(v >> 12) & 63];
        out += chars[(v >> 6) & 63];
        out += chars[v & 63];
    }
    if (i < data.size()) {
        unsigned v = data[i] << 16;
        if (i + 1 < data.size()) v |= data[i + 1] << 8;
        out += chars[(v >> 18) & 63];
        out += chars[(v >> 12) & 63];
        out += i + 1 < data.size() ? chars[(v >> 6) & 63] : '=';
        out += '=';
    }
    return out;
}

//****************************************************************************
// Drawing and capture

std::string outputDir = ODE_FIGURES_OUTPUT_DIR;
int current = 0;
int frame = 0;
Scene scene;

void drawShape(const Shape &sh)
{
    dsSetColorAlpha(sh.color.r, sh.color.g, sh.color.b, sh.color.a);
    double pos[3] = { sh.pos.x, sh.pos.y, sh.pos.z };
    switch (sh.kind) {
    case Shape::BOX: {
        double sides[3] = { sh.sides.x, sh.sides.y, sh.sides.z };
        dsDrawBoxD(pos, sh.R.m, sides);
        break;
    }
    case Shape::SPHERE:
        dsDrawSphereD(pos, sh.R.m, (float)sh.radius);
        break;
    case Shape::CYLINDER:
        dsDrawCylinderD(pos, sh.R.m, (float)sh.len, (float)sh.radius);
        break;
    case Shape::CAPSULE:
        dsDrawCapsuleD(pos, sh.R.m, (float)sh.len, (float)sh.radius);
        break;
    }
}

// Replaces drawstuff's sky, ground and lights with a plain background and
// softer lighting, and draws the shadows in a neutral grey. drawstuff sets its
// own lights at the start of every frame, so this runs on every frame too.
void drawScene()
{
    glClearColor(BACKGROUND[0], BACKGROUND[1], BACKGROUND[2], 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // The model-view matrix holds the camera, so these positions are in world
    // coordinates; w = 0 makes them directional lights.
    const GLfloat lightPos[4] = { LIGHT[0], LIGHT[1], LIGHT[2], 0 };
    const GLfloat fillPos[4] = { FILL[0], FILL[1], FILL[2], 0 };
    const GLfloat ambient[4] = { 1.0f, 1.0f, 1.0f, 1 };
    const GLfloat fill[4] = { 0.35f, 0.35f, 0.35f, 1 };
    const GLfloat black[4] = { 0, 0, 0, 1 };
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);
    glLightfv(GL_LIGHT0, GL_AMBIENT, ambient);
    glLightfv(GL_LIGHT1, GL_POSITION, fillPos);
    glLightfv(GL_LIGHT1, GL_AMBIENT, black);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, fill);
    glLightfv(GL_LIGHT1, GL_SPECULAR, black);

    // Shadows: the shapes flattened onto the ground (z = 0) along the light.
    // With the lights off and a white global ambient, drawstuff's material
    // (ambient = 0.3 x colour) gives a flat colour.
    static const GLfloat white[4] = { 1, 1, 1, 1 };
    static const GLfloat defaultAmbient[4] = { 0.2f, 0.2f, 0.2f, 1 };
    const GLfloat flatten[16] = { 1, 0, 0, 0,  0, 1, 0, 0,
        -LIGHT[0] / LIGHT[2], -LIGHT[1] / LIGHT[2], 0, 0,  0, 0, 0, 1 };
    glDisable(GL_LIGHT0);
    glDisable(GL_LIGHT1);
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, white);
    glPushMatrix();
    glMultMatrixf(flatten);
    for (size_t i = 0; i < scene.shapes.size(); ++i) {
        Shape sh = scene.shapes[i];
        sh.color.r = sh.color.g = sh.color.b = SHADOW / 0.3f;
        sh.color.a = 1;
        drawShape(sh);
    }
    glPopMatrix();
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, defaultAmbient);
    glEnable(GL_LIGHT0);
    glEnable(GL_LIGHT1);
    // The shadows lie on the ground, under everything else.
    glClear(GL_DEPTH_BUFFER_BIT);

    // Opaque shapes first, so that translucent ones blend over them.
    for (int pass = 0; pass < 2; ++pass)
        for (size_t i = 0; i < scene.shapes.size(); ++i)
            if ((scene.shapes[i].color.a < 1) == (pass == 1)) drawShape(scene.shapes[i]);
}

struct Projector
{
    double mv[16], proj[16];
    int vp[4];
    void capture()
    {
        glGetDoublev(GL_MODELVIEW_MATRIX, mv);
        glGetDoublev(GL_PROJECTION_MATRIX, proj);
        glGetIntegerv(GL_VIEWPORT, vp);
    }
    // Output-image pixel coordinates (origin top left) of a world point.
    void project(const Vec &p, double &x, double &y) const
    {
        double in[4] = { p.x, p.y, p.z, 1 }, eye[4], clip[4];
        for (int r = 0; r < 4; ++r) eye[r] = mv[r] * in[0] + mv[4 + r] * in[1] + mv[8 + r] * in[2] + mv[12 + r];
        for (int r = 0; r < 4; ++r)
            clip[r] = proj[r] * eye[0] + proj[4 + r] * eye[1] + proj[8 + r] * eye[2] + proj[12 + r] * eye[3];
        double nx = clip[0] / clip[3], ny = clip[1] / clip[3];
        x = (vp[0] + (nx + 1) * 0.5 * vp[2]) / SUPERSAMPLE;
        y = (vp[3] - (vp[1] + (ny + 1) * 0.5 * vp[3])) / SUPERSAMPLE;
    }
};

std::string number(double v)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", v);
    return buf;
}

std::string escape(const std::string &s)
{
    std::string out;
    for (char c : s) {
        if (c == '&') out += "&amp;";
        else if (c == '<') out += "&lt;";
        else if (c == '>') out += "&gt;";
        else out += c;
    }
    return out;
}

std::string text(double x, double y, const std::string &label, const char *anchor)
{
    return "<text x=\"" + number(x) + "\" y=\"" + number(y) + "\" text-anchor=\"" + anchor + "\">" +
        escape(label) + "</text>\n";
}

void writeFigure(const char *name)
{
    Projector pr;
    pr.capture();
    const int w = pr.vp[2], h = pr.vp[3];
    std::vector<unsigned char> pixels((size_t)w * h * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(pr.vp[0], pr.vp[1], w, h, GL_RGB, GL_UNSIGNED_BYTE, &pixels[0]);

    // Scale down, flip to top-first rows, and crop.
    const int ow = w / SUPERSAMPLE, fullHeight = h / SUPERSAMPLE;
    int top = scene.cropHeight > 0 ? scene.cropTop : 0;
    int oh = scene.cropHeight > 0 ? scene.cropHeight : fullHeight;
    if (top + oh > fullHeight) oh = fullHeight - top;
    std::vector<unsigned char> image((size_t)ow * oh * 3);
    for (int y = 0; y < oh; ++y)
        for (int x = 0; x < ow; ++x)
            for (int c = 0; c < 3; ++c) {
                int sum = 0;
                for (int sy = 0; sy < SUPERSAMPLE; ++sy)
                    for (int sx = 0; sx < SUPERSAMPLE; ++sx) {
                        int srcY = h - 1 - ((y + top) * SUPERSAMPLE + sy);
                        sum += pixels[((size_t)srcY * w + x * SUPERSAMPLE + sx) * 3 + c];
                    }
                image[((size_t)y * ow + x) * 3 + c] = (unsigned char)(sum / (SUPERSAMPLE * SUPERSAMPLE));
            }

    std::string svg;
    svg += "<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"" +
        std::to_string(ow) + "\" height=\"" + std::to_string(oh) + "\" viewBox=\"0 0 " + std::to_string(ow) +
        " " + std::to_string(oh) + "\">\n";
    svg += "<!-- Generated by docs/figures/figures.cpp; do not edit. -->\n";
    svg += "<defs>\n";
    for (size_t i = 0; i < scene.arrows.size(); ++i)
        svg += "<marker id=\"head" + std::to_string(i) + "\" viewBox=\"0 0 10 10\" refX=\"8\" refY=\"5\" "
            "markerWidth=\"7\" markerHeight=\"7\" orient=\"auto-start-reverse\"><path d=\"M0,0 L10,5 L0,10 z\" "
            "fill=\"" + scene.arrows[i].color + "\"/></marker>\n";
    svg += "</defs>\n";
    svg += "<image width=\"" + std::to_string(ow) + "\" height=\"" + std::to_string(oh) +
        "\" xlink:href=\"data:image/png;base64," + base64(encodePNG(image, ow, oh)) + "\"/>\n";
    svg += "<g transform=\"translate(0," + std::to_string(-top) + ")\" font-family=\"Helvetica, Arial, sans-serif\" "
        "font-size=\"15\" fill=\"#222\" stroke-linecap=\"round\">\n";
    const std::string halo = " stroke=\"#fff\" stroke-width=\"4\" paint-order=\"stroke\" stroke-linejoin=\"round\"";
    for (size_t i = 0; i < scene.arrows.size(); ++i) {
        const Arrow &a = scene.arrows[i];
        double x0, y0, x1, y1;
        pr.project(a.from, x0, y0);
        pr.project(a.to, x1, y1);
        svg += "<line x1=\"" + number(x0) + "\" y1=\"" + number(y0) + "\" x2=\"" + number(x1) + "\" y2=\"" +
            number(y1) + "\" stroke=\"" + a.color + "\" stroke-width=\"2.5\" marker-end=\"url(#head" +
            std::to_string(i) + ")\"/>\n";
        double dx = x1 - x0, dy = y1 - y0, len = std::sqrt(dx * dx + dy * dy);
        if (len > 0) { dx /= len; dy /= len; }
        if (a.atTail) {
            // Measure from the tail, pointing backwards.
            x1 = x0;
            y1 = y0;
            dx = -dx;
            dy = -dy;
        }
        double lx = x1 + dx * 14, ly = y1 + dy * 14 + 5;
        const char *anchor = dx > 0.35 ? "start" : (dx < -0.35 ? "end" : "middle");
        if (dy < -0.5 && std::fabs(dx) <= 0.35) ly -= 4;
        svg += "<g fill=\"" + a.color + "\"" + halo + ">" + text(lx, ly, a.label, anchor) + "</g>\n";
    }
    for (size_t i = 0; i < scene.callouts.size(); ++i) {
        const Callout &c = scene.callouts[i];
        double x, y;
        pr.project(c.target, x, y);
        double lx = x + c.dx, ly = y + c.dy;
        double ex = lx, ey = ly + (c.dy < 0 ? 4 : -14);
        svg += "<line x1=\"" + number(ex) + "\" y1=\"" + number(ey) + "\" x2=\"" + number(x) + "\" y2=\"" +
            number(y) + "\" stroke=\"#222\" stroke-width=\"1.2\"/>\n";
        svg += "<circle cx=\"" + number(x) + "\" cy=\"" + number(y) + "\" r=\"3\" fill=\"#222\"/>\n";
        svg += "<g" + halo + ">" + text(lx, ly, c.label, "middle") + "</g>\n";
    }
    for (size_t i = 0; i < scene.labels.size(); ++i) {
        const Label &l = scene.labels[i];
        double x, y;
        pr.project(l.at, x, y);
        svg += "<g" + halo + ">" + text(x + l.dx, y + l.dy, l.label, "middle") + "</g>\n";
    }
    svg += "</g>\n</svg>\n";

    std::string path = outputDir + "/" + name + ".svg";
    FILE *f = std::fopen(path.c_str(), "wb");
    if (!f) dsError("cannot write %s", path.c_str());
    std::fwrite(svg.data(), 1, svg.size(), f);
    std::fclose(f);
    std::printf("wrote %s (%dx%d)\n", path.c_str(), ow, oh);
}

void startFigure()
{
    world = dWorldCreate();
    scene = Scene();
    scene.cropTop = scene.cropHeight = 0;
    figures[current].build(scene);
    Vec d = scene.target - scene.eye;
    float xyz[3] = { (float)scene.eye.x, (float)scene.eye.y, (float)scene.eye.z };
    float hpr[3] = { (float)(std::atan2(d.y, d.x) * 180 / PI),
        (float)(std::atan2(d.z, std::sqrt(d.x * d.x + d.y * d.y)) * 180 / PI), 0 };
    dsSetViewpoint(xyz, hpr);
}

void endFigure()
{
    dWorldDestroy(world);
    world = 0;
}

void start()
{
    dsSetSphereQuality(3);
    dsSetCapsuleQuality(4);
    startFigure();
}

void step(int /*pause*/)
{
    drawScene();
    // The viewpoint set in startFigure() takes effect on the next frame.
    if (++frame < 3) return;
    writeFigure(figures[current].name);
    endFigure();
    frame = 0;
    if (++current == figureCount) {
        dsStop();
        return;
    }
    startFigure();
}

} // namespace

int main(int argc, char **argv)
{
    if (argc > 1 && argv[argc - 1][0] != '-') outputDir = argv[argc - 1];

    // The figures draw their own shadows and use no textures.
    std::vector<char *> args(argv, argv + argc);
    static char noShadows[] = "-noshadows", noTextures[] = "-notex";
    args.push_back(noShadows);
    args.push_back(noTextures);

    dInitODE2(0);
    dsFunctions fn;
    fn.version = DS_VERSION;
    fn.start = &start;
    fn.step = &step;
    fn.command = 0;
    fn.stop = 0;
    fn.path_to_textures = DRAWSTUFF_TEXTURE_PATH;
    dsSimulationLoop((int)args.size(), &args[0], WINDOW_WIDTH, WINDOW_HEIGHT, &fn);
    if (world) endFigure();
    dCloseODE();
    return 0;
}
