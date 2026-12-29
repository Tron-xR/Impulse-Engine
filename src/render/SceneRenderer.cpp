#define NOMINMAX
#include "render/SceneRenderer.h"

#include <windows.h>
#include <GL/gl.h>

#include <cmath>

namespace {

const Vec3 light_direction = Vec3(0.45f, 1.0f, 0.6f).normalized();

void vertex(const Vec3& v) { glVertex3f(v.x, v.y, v.z); }

void drawLine(const Vec3& first, const Vec3& second) {
    vertex(first);
    vertex(second);
}

void drawSphereSurface(float radius) {
    static GLuint list = 0;
    if (list == 0) {
        list = glGenLists(1);
        constexpr int rings = 12, slices = 20;
        const auto point = [&](int ring, int slice) {
            const float polar = ring * 3.14159265f / rings;
            const float around = slice * 6.28318531f / slices;
            const Vec3 n(std::sin(polar) * std::cos(around), std::cos(polar), std::sin(polar) * std::sin(around));
            glNormal3f(n.x, n.y, n.z);
            vertex(n);
        };
        glNewList(list, GL_COMPILE);
        for (int ring = 0; ring < rings; ++ring) {
            glBegin(GL_QUAD_STRIP);
            for (int slice = 0; slice <= slices; ++slice) {
                point(ring + 1, slice);
                point(ring, slice);
            }
            glEnd();
        }
        glEndList();
    }
    glPushMatrix();
    glScalef(radius, radius, radius);
    glCallList(list);
    glPopMatrix();
}

void drawSurface(const Shape& shape) {
    const Polyhedron* solid = shape.polyhedron();
    if (!solid) {
        drawSphereSurface(static_cast<const SphereShape&>(shape).radius);
        return;
    }
    for (const Polyhedron::Face& face : solid->faces) {
        glBegin(GL_POLYGON);
        glNormal3f(face.normal.x, face.normal.y, face.normal.z);
        for (int index : face.loop) vertex(solid->vertices[index]);
        glEnd();
    }
}

void drawEdges(const Shape& shape) {
    glBegin(GL_LINES);
    if (const Polyhedron* solid = shape.polyhedron()) {
        for (const Polyhedron::Edge& edge : solid->edges)
            drawLine(solid->vertices[edge.start], solid->vertices[edge.end]);
    } else {
        // One great circle makes the spin of a sphere visible.
        const float radius = static_cast<const SphereShape&>(shape).radius * 1.005f;
        for (int i = 0; i < 24; ++i) {
            const float from = i * 0.261799388f, to = from + 0.261799388f;
            drawLine(Vec3(std::cos(from), std::sin(from), 0) * radius,
                     Vec3(std::cos(to), std::sin(to), 0) * radius);
        }
    }
    glEnd();
}

void pushBodyTransform(const RigidBody& body) {
    const Mat3 r = body.orientation.toMat3();
    const float m[16] = {r.at(0, 0), r.at(1, 0), r.at(2, 0), 0, r.at(0, 1), r.at(1, 1), r.at(2, 1), 0,
                         r.at(0, 2), r.at(1, 2), r.at(2, 2), 0,
                         body.position.x, body.position.y, body.position.z, 1};
    glPushMatrix();
    glMultMatrixf(m);
}

void setBodyColor(const RigidBody& body) {
    Vec3 color(0.90f, 0.56f, 0.28f);
    if (body.isStatic) color = Vec3(0.58f, 0.64f, 0.72f);
    else if (body.isKinematic) color = Vec3(0.72f, 0.42f, 0.80f);
    else if (body.shape->type() == ShapeType::Sphere) color = Vec3(0.30f, 0.62f, 0.93f);
    else if (body.shape->type() == ShapeType::ConvexHull) color = Vec3(0.40f, 0.72f, 0.55f);
    if (body.isSleeping()) color *= 0.62f;
    glColor4f(color.x, color.y, color.z, body.isStatic ? 0.22f : 1.0f);
}

void applyCamera(const OrbitCamera& camera, float aspect) {
    constexpr float near_plane = 0.1f, far_plane = 200.0f;
    const float top = near_plane * camera.halfFovTangent;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glFrustum(-top * aspect, top * aspect, -top, top, near_plane, far_plane);
    const Vec3 r = camera.right(), u = camera.up(), f = camera.forward();
    const Vec3 eye = camera.position();
    const float view[16] = {r.x, u.x, -f.x, 0, r.y, u.y, -f.y, 0, r.z, u.z, -f.z, 0,
                            -r.dot(eye), -u.dot(eye), f.dot(eye), 1};
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixf(view);
    const float light[4] = {light_direction.x, light_direction.y, light_direction.z, 0};
    glLightfv(GL_LIGHT0, GL_POSITION, light);
}

// Ground sheet with lines that fade out with distance from the camera target.
void drawGrid(const OrbitCamera& camera, bool ground, bool lines) {
    constexpr int half = 40;
    const float cx = std::floor(camera.target.x), cz = std::floor(camera.target.z);
    if (ground) {
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(2.0f, 2.0f);
        glBegin(GL_TRIANGLE_FAN);
        glColor4f(0.155f, 0.165f, 0.185f, 1.0f);
        glVertex3f(cx, 0, cz);
        glColor4f(0.155f, 0.165f, 0.185f, 0.0f);
        for (int i = 0; i <= 48; ++i) {
            const float angle = -i * 0.13089969f;
            glVertex3f(cx + half * std::cos(angle), 0, cz + half * std::sin(angle));
        }
        glEnd();
        glDisable(GL_POLYGON_OFFSET_FILL);
    }
    if (!lines) return;
    const auto line = [&](bool along_x, int offset) {
        const float fixed = (along_x ? cz : cx) + offset;
        const float strength = 1.0f - std::abs(offset) / static_cast<float>(half);
        Vec3 color(0.36f, 0.38f, 0.42f);
        float alpha = std::fmod(std::abs(fixed), 5.0f) < 0.5f ? 0.55f : 0.22f;
        if (std::abs(fixed) < 0.5f) {
            color = along_x ? Vec3(0.80f, 0.30f, 0.32f) : Vec3(0.28f, 0.50f, 0.90f);
            alpha = 0.9f;
        }
        const float center = along_x ? cx : cz;
        const float reach = half * std::sqrt(std::fmax(0.0f, 1.0f - offset * offset / static_cast<float>(half * half)));
        const auto end = [&](float t, float a) {
            glColor4f(color.x, color.y, color.z, a);
            if (along_x) glVertex3f(center + t, 0.002f, fixed);
            else glVertex3f(fixed, 0.002f, center + t);
        };
        end(-reach, 0.0f);
        end(0.0f, alpha * strength);
        end(0.0f, alpha * strength);
        end(reach, 0.0f);
    };
    glLineWidth(1.0f);
    glBegin(GL_LINES);
    for (int i = -half; i <= half; ++i) {
        line(true, i);
        line(false, i);
    }
    glEnd();
}

// Flattens every body onto y = 0 along the light direction.
void drawShadows(const World& world) {
    const float sx = -light_direction.x / light_direction.y;
    const float sz = -light_direction.z / light_direction.y;
    const float flatten[16] = {1, 0, 0, 0, sx, 0, sz, 0, 0, 0, 1, 0, 0, 0.004f, 0, 1};
    glPushMatrix();
    glMultMatrixf(flatten);
    glColor3f(0.075f, 0.08f, 0.09f);
    for (size_t index = 0; index < world.bodyCount(); ++index) {
        const RigidBody& body = *world.body(index);
        if (!body.shape || body.shape->type() == ShapeType::Plane || body.isStatic) continue;
        pushBodyTransform(body);
        drawSurface(*body.shape);
        glPopMatrix();
    }
    glPopMatrix();
}

void drawBodies(const World& world, const ViewOptions& options, const RigidBody* selected, bool transparent) {
    for (size_t index = 0; index < world.bodyCount(); ++index) {
        const RigidBody& body = *world.body(index);
        if (!body.shape || body.shape->type() == ShapeType::Plane || body.isStatic != transparent) continue;
        pushBodyTransform(body);
        setBodyColor(body);
        if (!options.wireframe) {
            glEnable(GL_LIGHTING);
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(1.0f, 1.0f);
            drawSurface(*body.shape);
            glDisable(GL_POLYGON_OFFSET_FILL);
            glDisable(GL_LIGHTING);
        }
        if (&body == selected) {
            glColor4f(1.0f, 0.78f, 0.25f, 1.0f);
            glLineWidth(3.0f);
        } else if (options.wireframe) {
            setBodyColor(body);
        } else if (body.isStatic) glColor4f(0.65f, 0.72f, 0.82f, 0.6f);
        else glColor4f(0.05f, 0.06f, 0.08f, 0.7f);
        drawEdges(*body.shape);
        glLineWidth(1.3f);
        glPopMatrix();
    }
}

void drawOverlays(const World& world, const ViewOptions& options) {
    glBegin(GL_LINES);
    if (options.joints) {
        glColor3f(0.95f, 0.85f, 0.55f);
        for (const auto& joint : world.joints()) {
            if (const auto* rod = dynamic_cast<const DistanceJoint*>(joint.get())) {
                drawLine(rod->anchorA(), rod->anchorB());
            } else if (const auto* ball = dynamic_cast<const BallJoint*>(joint.get())) {
                if (!joint->a.isStatic) drawLine(joint->a.position, ball->anchorA());
                if (!joint->b.isStatic) drawLine(joint->b.position, ball->anchorB());
            }
        }
    }
    if (options.bounds) {
        glColor3f(0.45f, 0.85f, 0.55f);
        for (size_t index = 0; index < world.bodyCount(); ++index) {
            broad_phase_detail::Bounds bounds;
            if (!broad_phase_detail::boundsFor(*world.body(index), bounds)) continue;
            const auto corner = [&](int bits) {
                return Vec3((bits & 1) ? bounds.maximum.x : bounds.minimum.x,
                            (bits & 2) ? bounds.maximum.y : bounds.minimum.y,
                            (bits & 4) ? bounds.maximum.z : bounds.minimum.z);
            };
            for (int bits = 0; bits < 8; ++bits)
                for (int axis = 1; axis < 8; axis <<= 1)
                    if (!(bits & axis)) drawLine(corner(bits), corner(bits | axis));
        }
    }
    glEnd();
    if (!options.contacts) return;
    glDisable(GL_DEPTH_TEST);
    glPointSize(6.0f);
    for (const ContactConstraint& contact : world.contacts())
        for (int i = 0; i < contact.count; ++i) {
            const Vec3& point = contact.points[i].position;
            glColor3f(1.0f, 0.35f, 0.35f);
            glBegin(GL_POINTS);
            vertex(point);
            glEnd();
            glColor3f(1.0f, 0.9f, 0.3f);
            glBegin(GL_LINES);
            drawLine(point, point - contact.normal * 0.35f);
            glEnd();
        }
    glEnable(GL_DEPTH_TEST);
}

void drawBackdrop() {
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glBegin(GL_QUADS);
    glColor3f(0.095f, 0.10f, 0.115f);
    glVertex2f(-1, -1);
    glVertex2f(1, -1);
    glColor3f(0.17f, 0.185f, 0.215f);
    glVertex2f(1, 1);
    glVertex2f(-1, 1);
    glEnd();
}

bool worldHasGround(const World& world) {
    for (size_t index = 0; index < world.bodyCount(); ++index) {
        const Shape* shape = world.body(index)->shape.get();
        if (shape && shape->type() == ShapeType::Plane) return true;
    }
    return false;
}

}

void renderScene(const World& world, const OrbitCamera& camera, const ViewOptions& options,
                 const RigidBody* selected, int x, int y, int width, int height) {
    if (width <= 0 || height <= 0) return;
    float projection[16], model_view[16];
    glGetFloatv(GL_PROJECTION_MATRIX, projection);
    glGetFloatv(GL_MODELVIEW_MATRIX, model_view);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glDisable(GL_TEXTURE_2D);
    glShadeModel(GL_SMOOTH);
    glViewport(x, y, width, height);
    glScissor(x, y, width, height);
    glEnable(GL_SCISSOR_TEST);
    glClear(GL_DEPTH_BUFFER_BIT);
    glDisable(GL_DEPTH_TEST);
    drawBackdrop();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_LIGHT0);
    glEnable(GL_LINE_SMOOTH);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    const float ambient[4] = {0.40f, 0.42f, 0.46f, 1.0f};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
    applyCamera(camera, static_cast<float>(width) / height);

    const bool ground = worldHasGround(world);
    drawGrid(camera, ground, options.grid);
    if (ground && options.shadows && !options.wireframe) drawShadows(world);
    glLineWidth(1.3f);
    drawBodies(world, options, selected, false);
    drawOverlays(world, options);
    glDepthMask(GL_FALSE);  // see-through walls must not hide each other
    drawBodies(world, options, selected, true);

    glPopAttrib();
    glMatrixMode(GL_PROJECTION);
    glLoadMatrixf(projection);
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixf(model_view);
}
