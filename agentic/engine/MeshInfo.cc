// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/MeshInfo.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/ModelInfo.h"

namespace mcp::engine {

namespace {

using Point = std::array<double, 3>;

double tetrahedron(const Point& a, const Point& b, const Point& c) {
  return (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) +
          a[2] * (b[0] * c[1] - b[1] * c[0])) /
         6;
}

double triangle(const Point& a, const Point& b, const Point& c) {
  double u[3], v[3];
  for (int k = 0; k < 3; ++k) {
    u[k] = b[k] - a[k];
    v[k] = c[k] - a[k];
  }
  return std::hypot(u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                    u[0] * v[1] - u[1] * v[0]) /
         2;
}

}  // namespace

std::string xmlQuoted(const std::string& text) {
  std::string out = "\"";
  for (char c : text) {
    if (c == '&') {
      out += "&amp;";
    } else if (c == '<') {
      out += "&lt;";
    } else if (c == '"') {
      out += "&quot;";
    } else {
      out += c;
    }
  }
  return out + "\"";
}

json meshJson(const mjModel* m, int mesh) {
  const int vertices = m->mesh_vertnum[mesh], faces = m->mesh_facenum[mesh];
  const float* vert = m->mesh_vert + 3 * m->mesh_vertadr[mesh];
  const int* face = m->mesh_face + 3 * m->mesh_faceadr[mesh];
  // MuJoCo stores a mesh in its own frame; turn it back to that of the file
  mjtNum rotation[9];
  mju_quat2Mat(rotation, m->mesh_quat + 4 * mesh);
  std::vector<Point> points(vertices);
  std::vector<int> unique(vertices);
  std::map<std::array<float, 3>, int> known;
  Bounds bounds;
  for (int i = 0; i < vertices; ++i) {
    const mjtNum v[3] = {vert[3 * i], vert[3 * i + 1], vert[3 * i + 2]};
    for (int k = 0; k < 3; ++k) {
      points[i][k] = m->mesh_pos[3 * mesh + k] + rotation[3 * k] * v[0] +
                     rotation[3 * k + 1] * v[1] + rotation[3 * k + 2] * v[2];
    }
    bounds.add(points[i].data());
    unique[i] = known.try_emplace({vert[3 * i], vert[3 * i + 1], vert[3 * i + 2]}, i).first->second;
  }

  double volume = 0, area = 0;
  // in a closed surface every edge is used once in each direction
  std::map<std::pair<int, int>, int> edges;
  for (int i = 0; i < faces; ++i) {
    const int* f = face + 3 * i;
    volume += tetrahedron(points[f[0]], points[f[1]], points[f[2]]);
    area += triangle(points[f[0]], points[f[1]], points[f[2]]);
    for (int k = 0; k < 3; ++k) {
      const int a = unique[f[k]], b = unique[f[(k + 1) % 3]];
      if (a < b) ++edges[{a, b}];
      if (b < a) --edges[{b, a}];
    }
  }
  const auto open =
      std::count_if(edges.begin(), edges.end(), [](const auto& e) { return e.second; });
  json j{{"vertices", static_cast<int>(known.size())},
         {"faces", faces},
         {"bounds", bounds.toJson()},
         {"surfaceArea", number(area)},
         {"closed", open == 0}};
  if (open) {
    j["openEdges"] = open;
  } else {
    j["volume"] = number(std::abs(volume));
    if (volume < 0) j["insideOut"] = true;
  }

  if (const int address = m->mesh_graphadr[mesh]; address >= 0) {
    const int* graph = m->mesh_graph + address;
    const int hullVertices = graph[0], hullFaces = graph[1];
    const int* hull = graph + 2 + 3 * hullVertices + 3 * hullFaces;
    double hullVolume = 0;
    for (int i = 0; i < hullFaces; ++i) {
      hullVolume +=
          tetrahedron(points[hull[3 * i]], points[hull[3 * i + 1]], points[hull[3 * i + 2]]);
    }
    hullVolume = std::abs(hullVolume);
    j["hullVertices"] = hullVertices;
    j["hullVolume"] = number(hullVolume);
    if (!open && hullVolume > 0) {
      const double filled = std::abs(volume) / hullVolume;
      j["hullFilledPercent"] = number(std::round(1000 * filled) / 10);
      if (filled < 0.85) {
        j["collisionNote"] =
            "MuJoCo collides with the convex hull, so holes and hollows of this part behave as if "
            "they were filled. Where that matters, collide with several convex pieces or simple "
            "shapes, and keep this mesh for display only (contype=\"0\" conaffinity=\"0\").";
      }
      if (filled < 0.98) {
        j["massNote"] =
            "Set inertia=\"exact\" on this mesh: MuJoCo's default is only right for convex "
            "shapes, and makes others too heavy.";
      }
    }
  }
  return j;
}

json meshFileJson(const Project& project, const std::string& file) {
  std::filesystem::path path;
  try {
    path = project.resolve(file);
  } catch (const std::invalid_argument& e) {
    throw ToolError(e.what());
  }
  const std::string relative = project.relative(path);
  if (!std::filesystem::is_regular_file(path)) {
    throw ToolError("Mesh file '" + relative + "' does not exist");
  }
  // inertia from the surface also works for meshes that are not closed
  const std::string probe = ".mesh-info.xml";
  const Compiled compiled = compileModel(
      project, probe,
      {{probe, "<mujoco><asset><mesh name=\"m\" inertia=\"shell\" file=" + xmlQuoted(relative) +
                   "/></asset><worldbody><geom type=\"mesh\" mesh=\"m\"/></worldbody></mujoco>"}});
  if (!compiled.ok()) {
    throw ToolError("MuJoCo cannot use '" + relative + "': " + compiled.messages.front().text);
  }
  json j = meshJson(compiled.model.get(), 0);
  j["file"] = relative;
  // lengths of a file have no unit yet
  json& bounds = j["bounds"];
  bounds = json{{"min", bounds["minM"]}, {"max", bounds["maxM"]}, {"size", bounds["sizeM"]}};
  const double size = std::max({bounds["size"][0].get<double>(), bounds["size"][1].get<double>(),
                                bounds["size"][2].get<double>()});
  if (size >= 5) {
    j["likelyUnit"] = "millimetre";
    j["suggestedScale"] = "0.001 0.001 0.001";
  } else if (size < 1) {
    j["likelyUnit"] = "metre";
    j["suggestedScale"] = "1 1 1";
  } else {
    j["likelyUnit"] = "unknown";
    j["unitNote"] = "The largest side is " + number(size).dump() +
                    " units: a small part in millimetres or a large one in metres.";
  }
  return j;
}

}  // namespace mcp::engine
