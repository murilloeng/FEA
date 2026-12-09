//std
#include <cmath>
#include <vector>
#include <stdexcept>

//Canvas
#include "Canvas/inc/Math/vec2.hpp"
#include "Canvas/inc/Math/vec3.hpp"
#include "Canvas/inc/Vertices/Model3D.hpp"
#include "Canvas/inc/Objects/Tessellator.hpp"

//FEA
#include "FEA/inc/Draw/Data.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			//constructor
			Beam::Beam(void) : m_quadrature{2}
			{
				return;
			}

			//destructor
			Beam::~Beam(void)
			{
				return;
			}

			//data
			bool Beam::shear(void)
			{
				return m_shear;
			}
			bool Beam::shear(bool shear)
			{
				return m_shear = shear;
			}

			uint32_t Beam::draw_mesh(void)
			{
				return m_draw_mesh;
			}
			uint32_t Beam::draw_mesh(uint32_t draw_mesh)
			{
				return m_draw_mesh = draw_mesh;
			}

			math::quadrature::Quadrature& Beam::quadrature(void)
			{
				return m_quadrature;
			}

			//analysis
			void Beam::check(void)
			{
				Frame::check();
				if(m_section->fibers().empty() && m_material->inelastic())
				{
					throw std::runtime_error("Error: Beam element with empty fibers discretisation in inelastic analysis!");
				}
			}
			void Beam::setup(void)
			{
				Frame::setup();
				if(materials::Mechanic::inelastic())
				{
					m_points.clear();
					m_points.reserve(m_quadrature.order());
					const uint32_t stresses = this->stress_set();
					for(uint32_t i = 0; i < m_quadrature.order(); i++)
					{
						m_points.push_back(points::Section(m_section));
						for(points::Fiber& fiber : m_points[i].fibers())
						{
							fiber.material_point().setup(stresses);
						}
					}
				}
			}
			void Beam::update(void)
			{
				Frame::update();
				if(materials::Mechanic::inelastic())
				{
					for(points::Section& section : m_points)
					{
						for(points::Fiber& fiber : section.fibers())
						{
							fiber.material_point().update();
						}
					}
				}
			}
			void Beam::restore(void)
			{
				Frame::restore();
				if(materials::Mechanic::inelastic())
				{
					for(points::Section& section : m_points)
					{
						for(points::Fiber& fiber : section.fibers())
						{
							fiber.material_point().restore();
						}
					}
				}
			}

			//draw
			void Beam::draw_setup(draw::Data& data) const
			{
				//data
				const sections::Boundary boundary = m_section->boundary();
				const uint32_t nl = boundary.outlines();
				const uint32_t np = boundary.points().size() / 2;
				//setup
				if(data.m_what.volume() && nl)
				{
					data.m_counter_edges += 4 * np;
					data.m_counter_vertices += 2 * np * (m_draw_mesh + 3);
					data.m_counter_faces += 6 * np * m_draw_mesh + 6 * (np + 2 * nl - 4);
				}
				else
				{
					data.m_counter_edges += 2 * m_draw_mesh;
					data.m_counter_vertices += m_draw_mesh + 1;
				}
			}
			void Beam::draw_update(draw::Data& data) const
			{
				//data
				const sections::Boundary boundary = m_section->boundary();
				std::vector<math::Vec3> positions(m_draw_mesh + 1);
				std::vector<math::Mat3> rotations(m_draw_mesh + 1);
				//frames
				draw_frames(data, positions.data(), rotations.data());
				//update
				if(data.m_what.volume() && boundary.outlines())
				{
					draw_update_volume(data, boundary, positions.data(), rotations.data());
				}
				else
				{
					draw_update_lines(data, positions.data());
				}
			}
			void Beam::draw_update_lines(draw::Data& data, const math::Vec3* positions) const
			{
				//data
				uint32_t* ibo_ptr = data.m_ibo.data() + data.m_counter_dots + data.m_index_edges;
				canvas::vertices::Model3D* vbo_ptr = (canvas::vertices::Model3D*) data.m_vbo.data() + data.m_index_vertices;
				//ibo data
				for(uint32_t i = 0; i < m_draw_mesh; i++)
				{
					ibo_ptr[2 * i + 0] = data.m_index_vertices + i + 0;
					ibo_ptr[2 * i + 1] = data.m_index_vertices + i + 1;
				}
				//vbo data
				for(uint32_t i = 0; i <= m_draw_mesh; i++)
				{
					const math::Vec3& xs = positions[i];
					vbo_ptr[i].m_color = data.m_colors.elements();
					vbo_ptr[i].m_position = canvas::vec3(float(xs[0]), float(xs[1]), float(xs[2]));
				}
				//update
				data.m_index_edges += 2 * m_draw_mesh;
				data.m_index_vertices += m_draw_mesh + 1;
			}
			void Beam::draw_update_volume(draw::Data& data, const sections::Boundary& boundary, const math::Vec3* positions, const math::Mat3* rotations) const
			{
				//data
				const uint32_t nd = m_draw_mesh;
				const uint32_t nl = boundary.outlines();
				const uint32_t np = boundary.points().size() / 2;
				const uint32_t nt = np + 2 * nl - 4;
				const uint32_t vc = 2 * np * (nd + 1);
				const uint32_t ve = 2 * np * (nd + 2);
				const math::Vec3 light = math::Vec3(1, 2, 3).unit();
				std::vector<uint32_t> triangles(3 * nt);
				std::vector<canvas::vec2> vertices(np);
				uint32_t* ibo_ptr_edges = data.m_ibo.data() + data.m_counter_dots + data.m_index_edges;
				uint32_t* ibo_ptr_faces = data.m_ibo.data() + data.m_counter_dots + data.m_counter_edges + data.m_index_faces;
				canvas::vertices::Model3D* vbo_ptr = (canvas::vertices::Model3D*) data.m_vbo.data() + data.m_index_vertices;
				//shading
				const auto shade = [&data, &light](const math::Vec3& normal)
				{
					canvas::Color color = data.m_colors.elements();
					const float factor = float(0.3 + 0.6 * fabs(normal.inner(light)));
					for(uint32_t i = 0; i < 3; i++) color[i] *= factor;
					return color;
				};
				const auto position = [positions, rotations](uint32_t index, const double* point)
				{
					const math::Vec3 xp = positions[index] + rotations[index] * math::Vec3(0, point[0], point[1]);
					return canvas::vec3(float(xp[0]), float(xp[1]), float(xp[2]));
				};
				//tessellation
				for(uint32_t i = 0; i < np; i++)
				{
					vertices[i][0] = float(boundary.points()[2 * i + 0]);
					vertices[i][1] = float(boundary.points()[2 * i + 1]);
				}
				canvas::objects::Tessellator(vertices.data(), boundary.offsets().data(), nl, triangles.data()).tessellate();
				//sides
				for(uint32_t i = 0; i < nl; i++)
				{
					for(uint32_t j = 0; j < boundary.points(i); j++)
					{
						//data
						const uint32_t k = boundary.offsets()[i] + j;
						const double* p1 = boundary.point(i, j);
						const double* p2 = boundary.point(i, (j + 1) % boundary.points(i));
						const math::Vec3 normal = math::Vec3(0, p2[1] - p1[1], p1[0] - p2[0]).unit();
						//vbo data
						for(uint32_t s = 0; s <= nd; s++)
						{
							const uint32_t a = 2 * (np * s + k);
							vbo_ptr[a + 0].m_position = position(s, p1);
							vbo_ptr[a + 1].m_position = position(s, p2);
							vbo_ptr[a + 0].m_color = vbo_ptr[a + 1].m_color = shade(rotations[s] * normal);
						}
						//ibo data
						for(uint32_t s = 0; s < nd; s++)
						{
							const uint32_t a = data.m_index_vertices + 2 * (np * (s + 0) + k);
							const uint32_t b = data.m_index_vertices + 2 * (np * (s + 1) + k);
							ibo_ptr_faces[6 * (np * s + k) + 0] = a + 0;
							ibo_ptr_faces[6 * (np * s + k) + 1] = a + 1;
							ibo_ptr_faces[6 * (np * s + k) + 2] = b + 1;
							ibo_ptr_faces[6 * (np * s + k) + 3] = a + 0;
							ibo_ptr_faces[6 * (np * s + k) + 4] = b + 1;
							ibo_ptr_faces[6 * (np * s + k) + 5] = b + 0;
						}
					}
				}
				//caps
				for(uint32_t c = 0; c < 2; c++)
				{
					//data
					const uint32_t s = c * nd;
					const canvas::Color color = shade(rotations[s] * math::Vec3(1, 0, 0));
					uint32_t* ibo_ptr = ibo_ptr_faces + 6 * np * nd + 3 * nt * c;
					//vbo data
					for(uint32_t k = 0; k < np; k++)
					{
						vbo_ptr[vc + np * c + k].m_color = color;
						vbo_ptr[ve + np * c + k].m_color = data.m_colors.elements();
						vbo_ptr[vc + np * c + k].m_position = position(s, boundary.points().data() + 2 * k);
						vbo_ptr[ve + np * c + k].m_position = position(s, boundary.points().data() + 2 * k);
					}
					//ibo data
					for(uint32_t t = 0; t < 3 * nt; t++)
					{
						ibo_ptr[t] = data.m_index_vertices + vc + np * c + triangles[t];
					}
					for(uint32_t i = 0; i < nl; i++)
					{
						for(uint32_t j = 0; j < boundary.points(i); j++)
						{
							const uint32_t k = boundary.offsets()[i] + j;
							const uint32_t a = boundary.offsets()[i] + (j + 1) % boundary.points(i);
							ibo_ptr_edges[2 * np * c + 2 * k + 0] = data.m_index_vertices + ve + np * c + k;
							ibo_ptr_edges[2 * np * c + 2 * k + 1] = data.m_index_vertices + ve + np * c + a;
						}
					}
				}
				//update
				data.m_index_edges += 4 * np;
				data.m_index_vertices += 2 * np * (nd + 3);
				data.m_index_faces += 6 * np * nd + 6 * nt;
			}

			//static
			bool Beam::m_shear = false;
			uint32_t Beam::m_draw_mesh = 20;
		}
	}
}