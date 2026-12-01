#include "roscon_collision/sdf_distance.hpp"
namespace roscon_collision
{
SdfResults checkSdfOnCpu(
  const std::vector<Sphere> & spheres, const std::vector<SdfObject> & objects,
  const std::vector<SdfTriangle> & triangles, bool collision_only)
{
  SdfResults results;
  for (const Sphere & sphere : spheres) {
    for (const SdfObject & object : objects) {
      const double distance = sphereCenterDistance(sphere, object, triangles.data(), collision_only);
      results.distances.push_back(distance);
      results.collisions.push_back(distance <= sphere.radius);
    }
  }
  return results;
}

} // namespace roscon_collision
