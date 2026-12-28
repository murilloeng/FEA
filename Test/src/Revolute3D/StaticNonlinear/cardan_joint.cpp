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
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

/*
	Two shafts at 45 degrees linked by a Cardan joint, made of two revolute joints with perpendicular axes in series. A
	torque turns the first shaft by almost half a turn, against the torsion of the second one, which is clamped at its far
	end. The joint does not transmit the rotation uniformly: tan(q2) = cos(a) * tan(q1). The torque follows from the
	energy of the second shaft, whose bending is negligible.
*/

//data
static const uint32_t ne = 10;
static const double L = 1.00e+00;
static const double a = M_PI / 4;
static const double GJ = 1.00e+00;
static const double EI = 1.00e+05;

static double rotation(double q)
{
	return atan2(cos(a) * sin(q), cos(q));
}
static double torque(double q)
{
	return rotation(q) * cos(a) / (pow(cos(q), 2) + pow(cos(a) * sin(q), 2));
}

void test::revolute3D::static_nonlinear::cardan_joint(void)
{
	//data
	fea::Model model;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes: first shaft, cross and second shaft
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(0, 0, 0);
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne * cos(a), i * L / ne * sin(a), 0);
	}
	//joints
	model.mesh()->create_joint(joint::Revolute3D, {0, 1});
	model.mesh()->create_joint(joint::Revolute3D, {1, 2});
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->axis() = math::Vec3(0, 0, 1);
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(1))->axis() = math::Vec3(-sin(a), cos(a), 0);
	//elements
	section.area(1);
	section.inertia(0, 1);
	section.inertia(1, 1);
	material.elastic_modulus(EI);
	section.torsion_constant(2 * GJ / EI);
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(element::Beam3D, {i + 2, i + 3});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(&material);
	}
	//supports: bearing and clamp
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(ne + 2, dof::Translation_1);
	model.boundary()->create_support(ne + 2, dof::Translation_2);
	model.boundary()->create_support(ne + 2, dof::Translation_3);
	model.boundary()->create_support(ne + 2, dof::Rotation_1);
	model.boundary()->create_support(ne + 2, dof::Rotation_2);
	model.boundary()->create_support(ne + 2, dof::Rotation_3);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(0, dof::Rotation_1, GJ / L);
	//setup
	model.analysis()->solver_static_nonlinear()->enable();
	model.analysis()->solver_static_nonlinear()->silent(true);
	model.analysis()->solver_static_nonlinear()->step_max(220);
	model.analysis()->solver_static_nonlinear()->step_size(1.00e-02);
	model.analysis()->solver_static_nonlinear()->load_combination(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().node(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().dof(dof::Rotation_1);
	model.analysis()->solver_static_nonlinear()->convergence().type_add(math::solvers::Convergence::Type::State);
	model.analysis()->solver_static_nonlinear()->continuation().type(math::solvers::Continuation::Type::ArcLengthCylindrical);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 3D/Static Nonlinear/Cardan Joint");
	model.analysis()->solver_static_nonlinear()->save("Test/data/Revolute 3D/Static Nonlinear/Cardan Joint/data.txt", {
		{0, dof::Rotation_1}, {2, dof::Rotation_1}
	});
	//validator: torque and rotation of the second shaft
	validator.create_item();
	validator.create_item();
	validator.item(0)->function(torque);
	validator.item(1)->function([](double q){ return cos(a) * rotation(q); });
	validator.item(0)->load_numeric("Test/data/Revolute 3D/Static Nonlinear/Cardan Joint/data.txt", 0, 2);
	validator.item(1)->load_numeric("Test/data/Revolute 3D/Static Nonlinear/Cardan Joint/data.txt", 0, 1);
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 3D/Static Nonlinear/Cardan Joint/plot.gp");
}