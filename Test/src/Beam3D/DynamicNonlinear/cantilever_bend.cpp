//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Cantilever along an arc of 45 degrees, with a constant out of plane force suddenly applied at its free end. It vibrates
	in bending and torsion, with amplitudes as large as its length.
	Data and published curves: Le, Battini and Hjiaj, "Dynamics of 3D beam elements in a corotational context: a
	comparative study of established and new formulations", Finite Elem. Anal. Des. 61, 97-111, 2012, section 9.1.5. The
	curves were extracted from the vector figure 11.
	The rotational inertia of the paper is not the one of a section with these stiffnesses. The difference is given by a
	second layer of elements with rotational inertia and almost no stiffness or mass.
	The published curves have a delay of half a time step, so the force grows here during the first one.
	The time step is the one of the paper, 0.1, which affects the results.
*/

//data
static const uint32_t ne = 10;
static const uint32_t ns = 150;
static const double F = 5.00e+01;
static const double R = 1.50e+01;
static const double T = 1.50e+01;
static const double J = 1.00e+01;
static const double EA = 1.00e+06;
static const double EI = 1.00e+03;

void test::beam3D::dynamic_nonlinear::cantilever_bend(void)
{
	//data
	fea::Model model;
	sections::Generic beam, layer;
	math::validation::Validator validator;
	materials::Uniaxial beam_material, layer_material;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		const double t = M_PI_4 * i / ne;
		model.mesh()->create_node(R * sin(t), R * (1 - cos(t)), 0);
	}
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.shear_area(1, 2);
	beam.inertia(0, EI / EA);
	beam.inertia(1, EI / EA);
	beam.torsion_constant(EI / EA * 2);
	layer.inertia(0, 1);
	layer.inertia(1, 1);
	layer.area(1.00e-09);
	layer.shear_area(0, 1.00e-09);
	layer.shear_area(1, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(EA);
	layer_material.elastic_modulus(1.00e-06);
	layer_material.specific_mass(J - EI / EA);
	//elements
	for(uint32_t i = 0; i < 2 * ne; i++)
	{
		const uint32_t j = i % ne;
		model.mesh()->create_element(fea::mesh::elements::Type::Beam3D, {j, j + 1});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(i < ne ? &beam : &layer);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(i < ne ? &beam_material : &layer_material);
	}
	fea::mesh::elements::Beam::shear(true);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne, dof::Translation_3, F);
	model.boundary()->load_case(0)->load_node(0)->time_function([](double t){ return fmin(t * ns / T, 1); });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-05);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	model.save_results("Test/data/Beam 3D/Dynamic Nonlinear/Cantilever Bend");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Beam 3D/Dynamic Nonlinear/Cantilever Bend/data.txt", {
		{ne, dof::Translation_1}, {ne, dof::Translation_2}, {ne, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(5.00e-03);
		validator.item(i)->load_numeric("Test/data/Beam 3D/Dynamic Nonlinear/Cantilever Bend/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Beam 3D/Dynamic Nonlinear/Cantilever Bend/published.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 3D/Dynamic Nonlinear/Cantilever Bend/plot.gp");
}