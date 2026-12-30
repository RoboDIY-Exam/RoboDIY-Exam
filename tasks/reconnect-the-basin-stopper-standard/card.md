# Reconnect the stopper of a washbasin

| Field | Value |
|---|---|
| Setting | Dry bathroom vanity with two fixed-base Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5 CPU dynamics at 240 Hz |
| Print allowance | Three prints shared between the two stations |
| Author | Yunbei Zhang |

## Scenario

Reconnect the captive pop-up stopper, prove the rod engagement and cycle the lift handle.

The cap is visible above the bowl. The rod and lift linkage are visible through the open cabinet. The basin position and hanging strap adjustment vary. An opaque drain, baffle and side guide conceal the height and direction of the eye. Several tail lengths fit the same visible strap setting. The round cap has no orientation mark. The installed packing stack has a concealed take-up angle. Cameras show the rim, collar, exposed packing follower, clip and handle. The wrists sense contact.

## Acceptance

The four stages are **eye caught**, **retainer proved**, **strap clipped** and **done**. The ball must sit in its socket and the retained rod must hold the stopper through the proof pull. The wire must pass through a strap hole and both spring leaves. The handle alone must close, open and close the stopper. After release the stopper must stay closed and the handle must rest at the upper stop. Both stations share a 900 s clock. Each new print uses 60 s.

## Declared mechanisms

The joint paths start at `/World/Cell/Plumbing/`. Gravity acts on every workpiece.

- **Keeper** guides the captive stopper in lift and rotation. The upper keeper mark shows its travel limit. The rod contacts the bore in the concealed tail.
- **Insertion and BallPivot** guide the rod through the side port and let it rock in the socket. The service guide supports the loose rod. A mark shows its level position.
- **Thread, ThreadLead, NearCam and FarCam** link the nut's turn to its axial travel and the movement of the split retaining lip. The lip closes behind the seated ball. The short cam takes up the installed stack clearance and develops drag when the washer bears. The white mechanical indicator magnifies further travel against a graduated working band. Crushing the fibre thrust washer releases the retaining lip.
- **HandleStops and StrapSideplay** guide the handle and the hanging strap. The handle has a sprung upper detent. Wire contact with the perforations transmits the working stroke.
- **ClipGuide, inleafSpring and outleafSpring** guide the folded clip and its two sprung leaves. The two leaves hold the wire at the strap hole when their springs relax. The concealed formed roots give the punched lips different paths as the tabs close. The upper dial magnifies their relative height in the clip frame. The green band straddles level. Bending past the red line gives the roots a permanent set and the leaves lose their grip. A concentrated axial load from the wire end can also dish a punched lip.

## Damage and sensing

The web can split under an entry load. Tension on the cap can tear an engaged eye. Squeezing beyond the clip's closed stops can permanently set the leaves. The cabinet gauge measures combined inward load on the two leaves. The lower pointer shows the current load. The upper pointer holds the peak for the whole episode. The scale turns amber at 10 N. Opposing jaw forces can cancel at the wrist.

The rig is dry. Seat gap measures closure. The boot is drawn undeformed. The packing and leaf overloads latch in the mechanism and the verdict. The fracture surfaces are not rendered. The material limits apply to this replacement assembly.

## Assets and licences

The basin, tap, cabinet, linkage, tiles and mirror use task-authored geometry (CC-BY-4.0). The arms and stations use the platform Franka and RoboDIY assets. The bundled Poly Haven empty warehouse panorama provides the lighting (CC0).
