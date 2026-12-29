//std
#include <stdexcept>

//Math
#include "Math/inc/Groups/ASO3.hpp"
#include "Math/inc/Groups/GSO3.hpp"
#include "Math/inc/Linear/Matrix.hpp"

//Canvas
#include "Canvas/inc/Math/vec3.hpp"
#include "Canvas/inc/Vertices/Model3D.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Data.hpp"
#include "FEA/inc/Draw/Colors.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Joints/Joint.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Constraints/Constraint.hpp"

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			//constructor
			Joint::Joint(void)
			{
				return;
			}

			//destructor
			Joint::~Joint(void)
			{
				return;
			}

			//serialization
			void Joint::save(FILE* file) const
			{
				fprintf(file, "Index: %d Nodes: %zd - ", m_index, m_nodes.size());
				for(uint32_t node : m_nodes) fprintf(file, "%d ", node);
			}

			//analysis
			void Joint::check(void)
			{
				for(uint32_t node : m_nodes)
				{
					if(node >= m_mesh->nodes().size())
					{
						throw std::runtime_error("Error: Joint's node index is out of range!");
					}
				}
			}
			void Joint::setup(void)
			{
				return;
			}
			void Joint::start(void)
			{
				return;
			}
			void Joint::update(void)
			{
				return;
			}
			void Joint::restore(void)
			{
				return;
			}
			void Joint::compute(analysis::Data&)
			{
				return;
			}

			//link
			void Joint::create_link(void) const
			{
				//data
				const nodes::Node* node = m_mesh->node(m_nodes[0]);
				const math::Vec3 z0(m_mesh->node(m_nodes[0])->position());
				const math::Vec3 z1(m_mesh->node(m_nodes[1])->position());
				const uint32_t nc = m_mesh->model()->boundary()->constraints().size();
				const nodes::DOF dr[] = {nodes::DOF::Rotation_1, nodes::DOF::Rotation_2, nodes::DOF::Rotation_3};
				const nodes::DOF dt[] = {nodes::DOF::Translation_1, nodes::DOF::Translation_2, nodes::DOF::Translation_3};
				//constraints
				const math::Vec3 dz = z1 - z0;
				for(uint32_t i = 0; i < 3; i++)
				{
					//data
					const math::Vec3 e(i == 0, i == 1, i == 2);
					//constraint
					m_mesh->model()->boundary()->create_constraint(
						{m_nodes[1], m_nodes[0], m_nodes[0], m_nodes[0], m_nodes[0]},
						{dt[i], dt[i], dr[0], dr[1], dr[2]}
					);
					//function
					m_mesh->model()->boundary()->constraint(nc + i)->function([i, dz, node](double& f, const double* x){
						f = x[0] - x[1] + dz[i] - (node->rotation_gso3().matrix() * dz)[i];
					});
					//gradient
					m_mesh->model()->boundary()->constraint(nc + i)->gradient([e, dz, node](double* g, const double*){
						//data
						math::Vector<5> gc(math::Mode::zeros);
						const math::Mat3 T = node->rotation_aso3().jacobian();
						const math::Vec3 p = node->rotation_gso3().matrix().transpose() * e;
						//gradient
						gc[0] = +1;
						gc[1] = -1;
						gc.span<3, 1>(2, 0) = T.transpose() * p.cross(dz);
						//write
						gc.write(g);
					});
					//hessian
					m_mesh->model()->boundary()->constraint(nc + i)->hessian([e, dz, node](double* H, const double*){
						//data
						const math::ASO3 t = node->rotation_aso3();
						const math::Mat3 T = t.jacobian();
						math::Matrix<5, 5> Hc(math::Mode::zeros);
						const math::Vec3 p = node->rotation_gso3().matrix().transpose() * e;
						//hessian
						Hc.span<3, 3>(2, 2) = t.jacobian_gradient(p.cross(dz)) - T.transpose() * dz.spin() * p.spin() * T;
						//write
						Hc.write(H);
					});
					//motion
					m_mesh->model()->boundary()->constraint(nc + i)->motion([e, dz, node](double* b, double* c, double* k, const double* v, const double* a){
						//data
						math::Vector<5> bc(math::Mode::zeros);
						math::Vector<5> cc(math::Mode::zeros);
						math::Vector<5> kc(math::Mode::zeros);
						const math::Vec3 wr(v + 2), ar(a + 2);
						const math::Mat3 T = node->rotation_aso3().jacobian();
						const math::Vec3 p = node->rotation_gso3().matrix().transpose() * e;
						//motion
						bc[0] = +1;
						bc[1] = -1;
						bc.span<3, 1>(2, 0) = p.cross(dz);
						cc.span<3, 1>(2, 0) = p.cross(wr).cross(dz) + p.cross(wr.cross(dz));
						kc.span<3, 1>(2, 0) = T.transpose() * p.cross(ar.cross(dz) + wr.cross(wr.cross(dz)));
						//write
						bc.write(b);
						cc.write(c);
						kc.write(k);
					});
				}
			}
			void Joint::draw_link_setup(draw::Data& data) const
			{
				data.m_counter_edges += 2;
				data.m_counter_vertices += 2;
			}
			void Joint::draw_link_update(draw::Data& data) const
			{
				//data
				const uint32_t nn = m_mesh->nodes().size();
				uint32_t* ibo_ptr = data.m_ibo.data() + data.m_counter_dots + data.m_index_edges;
				const canvas::vec3 x1 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[0];
				const canvas::vec3 x2 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[1];
				canvas::vertices::Model3D* vbo_ptr = (canvas::vertices::Model3D*) data.m_vbo.data() + data.m_index_vertices;
				//ibo data
				ibo_ptr[0] = data.m_index_vertices + 0;
				ibo_ptr[1] = data.m_index_vertices + 1;
				//vbo data
				vbo_ptr[0].m_position = x1;
				vbo_ptr[1].m_position = x2;
				vbo_ptr[0].m_color = vbo_ptr[1].m_color = data.m_colors.joints();
				//update
				data.m_index_edges += 2;
				data.m_index_vertices += 2;
			}

			//static
			Mesh* Joint::m_mesh = nullptr;
		}
	}
}