//std
#include <vector>
#include <stdexcept>

//Math
#include "Math/inc/Linear/Matrix.hpp"

//Canvas
#include "Canvas/inc/Math/vec3.hpp"
#include "Canvas/inc/Vertices/Model3D.hpp"

//FEA
#include "FEA/inc/Draw/Data.hpp"
#include "FEA/inc/Draw/Draw.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Frame.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			//constructor
			Frame::Frame(void) : m_section{nullptr}
			{
				return;
			}

			//destructor
			Frame::~Frame(void)
			{
				return;
			}

			//data
			const sections::Section* Frame::section(void) const
			{
				return m_section;
			}
			const sections::Section* Frame::section(sections::Section* section)
			{
				return m_section = section;
			}

			uint32_t Frame::draw_mesh(void)
			{
				return m_draw_mesh;
			}
			uint32_t Frame::draw_mesh(uint32_t draw_mesh)
			{
				return m_draw_mesh = draw_mesh;
			}

			//analysis
			void Frame::check(void)
			{
				//data
				Mechanic::check();
				const math::Vec3 z1(node(0)->position());
				const math::Vec3 z2(node(1)->position());
				//check
				if(!m_section)
				{
					throw std::runtime_error("Error: Frame element has an unset section!");
				}
				if((z2 - z1).norm() == 0)
				{
					throw std::runtime_error("Error: Frame element has zero length!");
				}
			}
			void Frame::setup(void)
			{
				//data
				Mechanic::setup();
				const math::Vec3 z1(node(0)->position());
				const math::Vec3 z2(node(1)->position());
				//setup
				m_Lr = (z2 - z1).norm();
			}

			//draw
			void Frame::draw_setup(draw::Data& data) const
			{
				//data
				const sections::Boundary& boundary = m_section->boundary();
				const uint32_t nd = draw_segments(data);
				const uint32_t nl = boundary.outlines();
				const uint32_t np = boundary.points().size() / 2;
				//setup
				if(data.m_what.volume() && nl)
				{
					data.m_counter_edges += 4 * np;
					data.m_counter_vertices += 2 * np * (nd + 2);
					data.m_counter_faces += 6 * np * nd + 6 * (np + 2 * nl - 4);
				}
				else
				{
					data.m_counter_edges += 2 * nd;
					data.m_counter_vertices += nd + 1;
				}
			}
			void Frame::draw_update(draw::Data& data) const
			{
				//data
				const uint32_t nd = draw_segments(data);
				std::vector<canvas::Color> colors(nd + 1);
				std::vector<math::Vec3> positions(nd + 1);
				std::vector<math::Mat3> rotations(nd + 1);
				//frames
				draw_frames(data, positions.data(), rotations.data());
				//colors
				for(uint32_t i = 0; i <= nd; i++)
				{
					colors[i] = data.m_draw.color_element(m_index, m_nodes[0], m_nodes[1], float(i) / nd);
				}
				//update
				if(data.m_what.volume() && m_section->boundary().outlines())
				{
					draw_update_volume(data, positions.data(), rotations.data(), colors.data());
				}
				else
				{
					draw_update_lines(data, positions.data(), colors.data());
				}
			}
			uint32_t Frame::draw_segments(const draw::Data& data) const
			{
				return m_draw_mesh;
			}
			void Frame::draw_update_lines(draw::Data& data, const math::Vec3* positions, const canvas::Color* colors) const
			{
				//data
				const uint32_t nd = draw_segments(data);
				uint32_t* ibo_ptr = data.m_ibo.data() + data.m_counter_dots + data.m_index_edges;
				canvas::vertices::Model3D* vbo_ptr = (canvas::vertices::Model3D*) data.m_vbo.data() + data.m_index_vertices;
				//ibo data
				for(uint32_t i = 0; i < nd; i++)
				{
					ibo_ptr[2 * i + 0] = data.m_index_vertices + i + 0;
					ibo_ptr[2 * i + 1] = data.m_index_vertices + i + 1;
				}
				//vbo data
				for(uint32_t i = 0; i <= nd; i++)
				{
					const math::Vec3& xs = positions[i];
					vbo_ptr[i].m_color = colors[i];
					vbo_ptr[i].m_position = canvas::vec3(float(xs[0]), float(xs[1]), float(xs[2]));
				}
				//update
				data.m_index_edges += 2 * nd;
				data.m_index_vertices += nd + 1;
			}
			void Frame::draw_update_volume(draw::Data& data, const math::Vec3* positions, const math::Mat3* rotations, const canvas::Color* colors) const
			{
				//data
				const uint32_t nd = draw_segments(data);
				const sections::Boundary& boundary = m_section->boundary();
				const std::vector<uint32_t>& triangles = boundary.triangles();
				const uint32_t nl = boundary.outlines();
				const uint32_t np = boundary.points().size() / 2;
				const uint32_t nt = np + 2 * nl - 4;
				const uint32_t vc = 2 * np * (nd + 1);
				uint32_t* ibo_ptr_edges = data.m_ibo.data() + data.m_counter_dots + data.m_index_edges;
				uint32_t* ibo_ptr_faces = data.m_ibo.data() + data.m_counter_dots + data.m_counter_edges + data.m_index_faces;
				canvas::vertices::Model3D* vbo_ptr = (canvas::vertices::Model3D*) data.m_vbo.data() + data.m_index_vertices;
				const auto position = [positions, rotations](uint32_t index, const double* point)
				{
					const math::Vec3 xp = positions[index] + rotations[index] * math::Vec3(0, point[0], point[1]);
					return canvas::vec3(float(xp[0]), float(xp[1]), float(xp[2]));
				};
				//sides
				for(uint32_t i = 0; i < nl; i++)
				{
					for(uint32_t j = 0; j < boundary.points(i); j++)
					{
						//data
						const uint32_t k = boundary.offsets()[i] + j;
						const double* p1 = boundary.point(i, j);
						const double* p2 = boundary.point(i, (j + 1) % boundary.points(i));
						//vbo data
						for(uint32_t s = 0; s <= nd; s++)
						{
							const uint32_t a = 2 * (np * s + k);
							vbo_ptr[a + 0].m_position = position(s, p1);
							vbo_ptr[a + 1].m_position = position(s, p2);
							vbo_ptr[a + 0].m_color = vbo_ptr[a + 1].m_color = colors[s];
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
					uint32_t* ibo_ptr = ibo_ptr_faces + 6 * np * nd + 3 * nt * c;
					//vbo data
					for(uint32_t k = 0; k < np; k++)
					{
						vbo_ptr[vc + np * c + k].m_color = colors[s];
						vbo_ptr[vc + np * c + k].m_position = position(s, boundary.points().data() + 2 * k);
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
							ibo_ptr_edges[2 * np * c + 2 * k + 0] = data.m_index_vertices + vc + np * c + k;
							ibo_ptr_edges[2 * np * c + 2 * k + 1] = data.m_index_vertices + vc + np * c + a;
						}
					}
				}
				//update
				data.m_index_edges += 4 * np;
				data.m_index_vertices += 2 * np * (nd + 2);
				data.m_index_faces += 6 * np * nd + 6 * nt;
			}

			//static
			uint32_t Frame::m_draw_mesh = 20;
		}
	}
}