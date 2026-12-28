//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Joints/Revolute3D.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Nodal/Nodal.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

/*
	Bennett linkage: closed loop of four equal bars with four skew hinges, each one perpendicular to its two bars. A loop
	of four hinges is rigid in general, but this geometry folds from a wide spatial frame to a bundle of bars. Two opposite
	corners are pulled apart, against springs at the other two.
	With the corners at (+-p, 0, 0) and (0, +-q, -h), the lengths of the bars and the angles between the axes at their ends
	are constant, which gives q(p) and h(p). The force follows from the energy of the springs. The bars are beams with
	negligible deformations, because the constraints of rigid bars would be redundant.
*/

//data
static const double L = 1.00e+00;
static const double K = 1.00e+00;
static const double E = 1.00e+07;
static const double p0 = 5.00e-01;
static const double c2 = 1.00e-01;

//c2: squared cosine of the angle between the axes at the ends of the bars
static double function_q(double p)
{
	return L * sqrt((L * L - p * p) * c2 / (p * p + (L * L - p * p) * c2));
}
static double function_h(double p)
{
	return sqrt(L * L - p * p - pow(function_q(p), 2));
}
static double function_f(double p)
{
	const double q = function_q(p);
	const double b = p * p + (L * L - p * p) * c2;
	return K * (function_q(p0) - q) * pow(L, 4) * c2 * p / q / b / b;
}

void test::revolute3D::static_nonlinear::bennett_linkage(void)
{
	//data
	fea::Model model;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const double q0 = function_q(p0);
	const double h0 = function_h(p0);
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//corners
	const math::Vec3 x[] = {{+p0, 0, 0}, {0, +q0, -h0}, {-p0, 0, 0}, {0, -q0, -h0}};
	const math::Vec3 s[] = {{-h0, 0, p0}, {0, h0, q0}, {+h0, 0, p0}, {0, -h0, q0}};
	//nodes: each bar has its own
	for(uint32_t i = 0; i < 4; i++)
	{
		model.mesh()->create_node(x[i].data());
		model.mesh()->create_node(x[(i + 1) % 4].data());
	}
	//elements
	section.area(1);
	section.inertia(0, 1);
	section.inertia(1, 1);
	section.torsion_constant(1);
	material.elastic_modulus(E);
	for(uint32_t i = 0; i < 4; i++)
	{
		model.mesh()->create_element(element::Beam3D, {2 * i, 2 * i + 1});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(&material);
	}
	//joints: from the end of each bar to the beginning of the next one
	for(uint32_t i = 0; i < 4; i++)
	{
		model.mesh()->create_joint(joint::Revolute3D, {2 * i, (2 * i + 7) % 8});
		((fea::mesh::joints::Revolute3D*) model.mesh()->joint(i))->axis() = s[i];
	}
	//springs
	for(uint32_t i = 0; i < 2; i++)
	{
		model.mesh()->create_element(element::Nodal, {4 * i + 2});
		((fea::mesh::elements::Nodal*) model.mesh()->element(i + 4))->stiffness(K);
		((fea::mesh::elements::Nodal*) model.mesh()->element(i + 4))->dof(dof::Translation_2);
	}
	//supports: symmetry
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(4, dof::Translation_2);
	model.boundary()->create_support(4, dof::Translation_3);
	model.boundary()->create_support(2, dof::Translation_1);
	model.boundary()->create_support(6, dof::Translation_1);
	model.boundary()->create_dependency(2, dof::Translation_3, 6, dof::Translation_3);
	//loads
	model.boundary()->create_load_case();
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->load_case(0)->create_load_node(0, dof::Translation_1, +K * L);
	model.boundary()->load_case(0)->create_load_node(4, dof::Translation_1, -K * L);
	//setup
	model.analysis()->solver_static_nonlinear()->enable();
	model.analysis()->solver_static_nonlinear()->silent(true);
	model.analysis()->solver_static_nonlinear()->step_max(200);
	model.analysis()->solver_static_nonlinear()->step_size(5.00e-03);
	model.analysis()->solver_static_nonlinear()->load_combination(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().node(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().dof(dof::Translation_1);
	model.analysis()->solver_static_nonlinear()->stop_criteria().state_max(4.80e-01);
	model.analysis()->solver_static_nonlinear()->convergence().type_add(math::solvers::Convergence::Type::State);
	model.analysis()->solver_static_nonlinear()->stop_criteria().add_type(math::solvers::StopCriteria::Type::StateLimitMaximum);
	model.analysis()->solver_static_nonlinear()->continuation().type(math::solvers::Continuation::Type::ArcLengthCylindrical);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 3D/Static Nonlinear/Bennett Linkage");
	model.analysis()->solver_static_nonlinear()->save("Test/data/Revolute 3D/Static Nonlinear/Bennett Linkage/data.txt", {
		{0, dof::Translation_1}, {2, dof::Translation_2}, {2, dof::Translation_3}
	});
	//validator: corners and force
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Revolute 3D/Static Nonlinear/Bennett Linkage/data.txt", 0, i + 1);
	}
	validator.item(2)->function([](double u){ return function_f(p0 + u) / K / L; });
	validator.item(0)->function([](double u){ return function_q(p0 + u) - function_q(p0); });
	validator.item(1)->function([](double u){ return function_h(p0) - function_h(p0 + u); });
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 3D/Static Nonlinear/Bennett Linkage/plot.gp");
}