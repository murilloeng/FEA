//std
#include <stdexcept>

//Materials
#include "Materials/inc/Mechanic/Stress.hpp"
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//FEA
#include "FEA/inc/Draw/Data.hpp"
#include "FEA/inc/Draw/Draw.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Force.hpp"
#include "FEA/inc/Analysis/Assembler/Data.hpp"
#include "FEA/inc/Analysis/Assembler/Request.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			//constructor
			Truss::Truss(void) : m_sr{0}
			{
				return;
			}

			//destructor
			Truss::~Truss(void)
			{
				return;
			}

			//save
			void Truss::save(FILE* file) const
			{
				Frame::save(file);
				fprintf(file, "Residual stress: %+.6e Strain measure: %d ", m_sr, uint32_t(m_strain_measure));
			}

			//data
			double Truss::residual_stress(double sr)
			{
				return m_sr = sr;
			}
			double Truss::residual_stress(void) const
			{
				return m_sr;
			}

			StrainMeasure Truss::strain_measure(void)
			{
				return m_strain_measure;
			}
			StrainMeasure Truss::strain_measure(StrainMeasure strain_measure)
			{
				return m_strain_measure = strain_measure;
			}

			uint32_t Truss::force_set(void) const
			{
				return 1 << uint32_t(Force::Axial);
			}

			//analysis
			void Truss::check(void)
			{
				Frame::check();
				if(!dynamic_cast<const materials::Uniaxial*>(m_material))
				{
					throw std::runtime_error("Error: Truss element must have an Uniaxial material!");
				}
			}
			void Truss::setup(void)
			{
				Frame::setup();
				m_point.setup(1 << uint32_t(materials::Stress::Type::s11));
			}
			void Truss::update(void)
			{
				m_point.update();
			}
			void Truss::restore(void)
			{
				m_point.restore();
			}
			void Truss::compute_inertia(analysis::Data& data) const
			{
				//data
				const uint32_t nd = m_dof_indexes.size() / 2;
				const double m = m_material->specific_mass() * m_section->area() * m_Lr;
				//kinetic energy
				if(data.m_request->m_T)
				{
					data.m_T = 0;
					for(uint32_t i = 0; i < nd; i++)
					{
						const double v1 = node(0)->velocity(nodes::DOF(i));
						const double v2 = node(1)->velocity(nodes::DOF(i));
						data.m_T += m * (v1 * v1 + v1 * v2 + v2 * v2) / 6;
					}
				}
				//inertial force
				if(data.m_request->m_f && data.m_request->m_time)
				{
					for(uint32_t i = 0; i < nd; i++)
					{
						const double a1 = node(0)->acceleration(nodes::DOF(i));
						const double a2 = node(1)->acceleration(nodes::DOF(i));
						data.m_f[i + 0 * nd] += m * (2 * a1 + a2) / 6;
						data.m_f[i + 1 * nd] += m * (a1 + 2 * a2) / 6;
					}
				}
				//tangents
				for(uint32_t i = 0; i < 2 * nd; i++)
				{
					for(uint32_t j = 0; j < 2 * nd; j++)
					{
						if(data.m_request->m_C) data.m_C[i + 2 * nd * j] = 0;
						if(data.m_request->m_M) data.m_M[i + 2 * nd * j] = i == j ? m / 3 : i % nd == j % nd ? m / 6 : 0;
					}
				}
			}
			void Truss::compute_forces(double* forces, const double* dx)
			{
				//data
				math::Vec3 xr(0, 0, 0);
				const double A = m_section->area();
				const uint32_t nd = m_dof_indexes.size() / 2;
				for(uint32_t i = 0; i < nd; i++)
				{
					const nodes::DOF dof = nodes::DOF(i);
					xr[i] = node(1)->position()[i] + node(1)->state(dof) - node(0)->position()[i] - node(0)->state(dof);
				}
				//strain
				const double Ln = xr.norm();
				const double em = elements::strain_measure(m_strain_measure, Ln / m_Lr);
				const double eh = elements::strain_hessian(m_strain_measure, Ln / m_Lr);
				const double eg = elements::strain_gradient(m_strain_measure, Ln / m_Lr);
				//material
				double sn, Cn;
				((const materials::Uniaxial*) m_material)->return_mapping(sn, Cn, em, m_sr, m_point);
				//force
				double& fn = forces[uint32_t(Force::Axial)] = sn * A * eg;
				//linear
				if(!dx) return;
				const double Kn = (Cn * eg * eg + sn * eh) * A / m_Lr;
				for(uint32_t i = 0; i < nd; i++) fn += Kn * xr[i] / Ln * (dx[nd + i] - dx[i]);
			}

			//draw
			uint32_t Truss::draw_segments(const draw::Data& data) const
			{
				return data.m_draw.mode() == draw::Mode::ResultsNodes ? m_draw_mesh : 1;
			}
			void Truss::draw_frames(const draw::Data& data, math::Vec3* positions, math::Mat3* rotations) const
			{
				//data
				const uint32_t nd = draw_segments(data);
				const uint32_t nn = m_mesh->nodes().size();
				const math::Vec3 z1(node(0)->position());
				const math::Vec3 z2(node(1)->position());
				const float* p1 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[0];
				const float* p2 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[1];
				//axes
				const math::Vec3 x1(p1[0], p1[1], p1[2]);
				const math::Vec3 x2(p2[0], p2[1], p2[2]);
				const math::Vec3 e2(0, 1, 0), e3(0, 0, 1);
				const math::Vec3 er = e3.cross((z2 - z1).unit()).norm() > 1.00e-02 ? e3 : e2;
				const math::Vec3 t1 = (x2 - x1).unit();
				const math::Vec3 t2 = er.cross(t1).unit();
				const math::Vec3 t3 = t1.cross(t2);
				//frames
				for(uint32_t i = 0; i <= nd; i++)
				{
					rotations[i] = {t1, t2, t3};
					positions[i] = x1 + double(i) / nd * (x2 - x1);
				}
			}

			//static
			StrainMeasure Truss::m_strain_measure = StrainMeasure::Linear;
		}
	}
}