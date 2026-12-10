#include "iot-dataset.h"

// =====================================================
// 2. Modules NS-3 fondamentaux
// =====================================================
#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/mobility-module.h"
#include "ns3/internet-module.h"
#include "ns3/applications-module.h"

// =====================================================
// 3. Modules LoRa
// =====================================================
#include "ns3/end-device-lora-phy.h"
#include "ns3/gateway-lora-phy.h"
#include "ns3/class-a-end-device-lorawan-mac.h"
#include "ns3/gateway-lorawan-mac.h"
#include "ns3/lora-helper.h"
#include "ns3/periodic-sender-helper.h"
#include "ns3/forwarder-helper.h"
#include "ns3/network-server-helper.h"
#include "ns3/lora-device-address-generator.h"

// =====================================================
// 4. Modules WiFi
// =====================================================
#include "ns3/wifi-module.h"
#include "ns3/yans-wifi-helper.h"


// =====================================================
// 6. Modules Sigfox complémentaires
// =====================================================
#include "ns3/names.h"
#include "ns3/pointer.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/position-allocator.h"
#include "ns3/double.h"
#include "ns3/random-variable-stream.h"
#include "ns3/command-line.h"

// =====================================================
// 7. Bibliothèques C++
// =====================================================
#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <sys/resource.h>
#include <sys/time.h>

using namespace std;
using namespace ns3;
using namespace lorawan;
using namespace sigfox;



// Global variables

NetDeviceContainer adhocDevices;


// LoRa variables
LoraPhyHelper phyHelper;
LorawanMacHelper macHelper;
LoraHelper helper;
Ptr<LoraChannel> channel;
NetDeviceContainer endDevicesNetDevices;
NetDeviceContainer gatewayNetDevices;
NodeContainer gateways;
NodeContainer endDevices;




// Application containers

ApplicationContainer serverApps;


    int main(int argc, char *argv[])
    {
uint32_t seedRun = 1;
std::string outFile = "dataset.csv";


    // --- 1. Déclarations et Valeurs par Défaut ---
   
   
    // --- 2. Configuration de CommandLine ---
    CommandLine cmd(__FILE__);
    cmd.AddValue("nbreNode", "Nombre total de noeuds dans la simulation", nbreNode);
    cmd.AddValue("simTime", "Temps total de la simulation (en secondes)", TotalTime);
    cmd.AddValue("areaX", "Longueur de la zone de simulation (X)", areaSizeX);
    cmd.AddValue("areaY", "Largeur de la zone de simulation (Y)", areaSizeY);
    cmd.AddValue("seed",     "RNG run number", seedRun);
    cmd.AddValue("outFile",  "Output CSV", outFile);
    cmd.Parse(argc, argv);


RngSeedManager::SetSeed(12345);
RngSeedManager::SetRun(seedRun);   
    

    
    Time simulationEnd = Seconds(TotalTime);
  
  techSelector = CreateObject<UniformRandomVariable>();
        techSelector->SetAttribute("Min", DoubleValue(0.0));
        techSelector->SetAttribute("Max", DoubleValue(3.0));
        
       // =========================================
        // Configuration Globale Routage
        // =========================================
        Config::SetDefault("ns3::Ipv4GlobalRouting::RespondToInterfaceEvents", BooleanValue(false));
        Config::SetDefault("ns3::Ipv4GlobalRouting::RandomEcmpRouting", BooleanValue(false));
    
        // =========================================
        // Logging
        // =========================================
        LogComponentEnable("HybridNetwork", LOG_LEVEL_ALL);
        LogComponentEnable("UdpClient",     LOG_LEVEL_INFO);
        LogComponentEnable("UdpServer",     LOG_LEVEL_INFO);
    
       
        // =========================================
        // Création des nœuds
        // =========================================
        NS_LOG_INFO("Creating nodes...");
        adhocNodes.Create(nbreNode);
    
        Ptr<Node> serverNode = adhocNodes.Get(nbreNode - 1);
    
        NodeContainer apNode;
        apNode.Create(1);
        gateways.Create(1);
        sigfoxgateways.Create(1);
    
     
    
        for (uint32_t i = 0; i < adhocNodes.GetN() - 1; ++i)
            endDevices.Add(adhocNodes.Get(i));
        for (uint32_t i = 0; i < adhocNodes.GetN() - 1; ++i)
            sigfoxendDevices.Add(adhocNodes.Get(i));
    
        // =========================================
        // Mobilité
        // =========================================
      
    
        NS_LOG_INFO("Setting up mobility...");
    
// =========================================================================
Ptr<RandomRectanglePositionAllocator> positionAlloc = CreateObject<RandomRectanglePositionAllocator>();
positionAlloc->SetX(CreateObjectWithAttributes<UniformRandomVariable>("Min", DoubleValue(0.0), "Max", DoubleValue(areaSizeX)));
positionAlloc->SetY(CreateObjectWithAttributes<UniformRandomVariable>("Min", DoubleValue(0.0), "Max", DoubleValue(areaSizeY)));



     // =========================================================================
     // 1. Point d'Accès WiFi : PLEIN CENTRE (Z = 2.5m)
     // Placement dynamique : (areaSizeX / 2.0, areaSizeY / 2.0)
     // =========================================================================
     MobilityHelper mobilityAp;
     Ptr<ListPositionAllocator> apPos = CreateObject<ListPositionAllocator>();
     apPos->Add(Vector(areaSizeX / 2.0, areaSizeY / 2.0, 2.5)); 
     mobilityAp.SetPositionAllocator(apPos);
     mobilityAp.SetMobilityModel("ns3::ConstantPositionMobilityModel");
     mobilityAp.Install(apNode);
     
     // =========================================================================
     // 2. CONFIGURATION DU SERVEUR : POSITION DYNAMIQUE ET PROCHE (Z = 2.0m)
     // Placement dynamique : à 70% de X et 30% de Y pour garder un ratio similaire à (280, 120) sur (400, 400)
     // =========================================================================
     Ptr<ConstantPositionMobilityModel> serverMob = CreateObject<ConstantPositionMobilityModel>();
     serverNode->AggregateObject(serverMob);

     Vector serverFixedPos = Vector(areaSizeX * 0.7, areaSizeY * 0.3, 2.0); 
     serverMob->SetPosition(serverFixedPos);

     // =========================================================================
     // 3. Gateway LoRaWAN : ANGLE NORD-EST (Z = 10.0m)
     // Placement dynamique : à 90% de X et 90% de Y 
     // =========================================================================
     MobilityHelper mobilityGw;
     Ptr<ListPositionAllocator> allocatorGw = CreateObject<ListPositionAllocator>();
     allocatorGw->Add(Vector(areaSizeX * 0.9, areaSizeY * 0.9, 10.0)); 
     mobilityGw.SetPositionAllocator(allocatorGw);
     mobilityGw.SetMobilityModel("ns3::ConstantPositionMobilityModel");
     mobilityGw.Install(gateways);
     
     // =========================================================================
     // 4. Gateway Sigfox : ANGLE NORD-OUEST (Z = 10.0m)
     // Placement dynamique : à 10% de X et 90% de Y 
     // =========================================================================
     MobilityHelper mobilityGwSigfox;
     Ptr<ListPositionAllocator> allocatorGwSigfox = CreateObject<ListPositionAllocator>();
     allocatorGwSigfox->Add(Vector(areaSizeX * 0.1, areaSizeY * 0.9, 10.0)); 
     mobilityGwSigfox.SetPositionAllocator(allocatorGwSigfox);
     mobilityGwSigfox.SetMobilityModel("ns3::ConstantPositionMobilityModel");
     mobilityGwSigfox.Install(sigfoxgateways);

     MobilityHelper mobilityDefault;
mobilityDefault.SetPositionAllocator(positionAlloc);
mobilityDefault.SetMobilityModel("ns3::ConstantPositionMobilityModel");
mobilityDefault.Install(adhocNodes);
    
        wifiApPosition   = apNode.Get(0)->GetObject<MobilityModel>()->GetPosition();
        loraGwPosition   = gateways.Get(0)->GetObject<MobilityModel>()->GetPosition();
        sigfoxGwPosition = sigfoxgateways.Get(0)->GetObject<MobilityModel>()->GetPosition();
    
        
    
        // =========================================
        //  Configuration LoRa
        // =========================================
       
auto makeLoraLoss = []() {
    auto l = CreateObject<LogDistancePropagationLossModel>();
    l->SetPathLossExponent(2.8);  // Modèle urbain/semi-urbain LPWAN
    l->SetReference(1.0, 31.2);   // Perte à 1m pour la fréquence 868 MHz (Formule de Friis)
    return l;
};
auto makeLoraDelay = []() {
    return CreateObject<ConstantSpeedPropagationDelayModel>();
};
        NS_LOG_INFO("Setting up LoRa channel...");
     channel = CreateObject<LoraChannel>(makeLoraLoss(), makeLoraDelay());
    
        phyHelper = LoraPhyHelper();
        phyHelper.SetChannel(channel);
        macHelper = LorawanMacHelper();
        helper    = LoraHelper();
        helper.EnablePacketTracking();
    
        phyHelper.SetDeviceType(LoraPhyHelper::GW);
        macHelper.SetDeviceType(LorawanMacHelper::GW);
        gatewayNetDevices = helper.Install(phyHelper, macHelper, gateways);
    
        uint8_t  nwkId   = 54;
        uint32_t nwkAddr = 1864;
        Ptr<LoraDeviceAddressGenerator> addrGen =
            CreateObject<LoraDeviceAddressGenerator>(nwkId, nwkAddr);
        phyHelper.SetDeviceType(LoraPhyHelper::ED);
        macHelper.SetDeviceType(LorawanMacHelper::ED_A);
        macHelper.SetAddressGenerator(addrGen);
        macHelper.SetRegion(LorawanMacHelper::EU);
        endDevicesNetDevices = helper.Install(phyHelper, macHelper, endDevices);
        // ✅ REMPLACER PAR : SF7 fixe pour tous les end devices
for (uint32_t i = 0; i < endDevicesNetDevices.GetN(); ++i)
{
    Ptr<LoraNetDevice> loraNetDevice = DynamicCast<LoraNetDevice>(endDevicesNetDevices.Get(i));
    if (loraNetDevice)
    {
        Ptr<EndDeviceLorawanMac> edMac = DynamicCast<EndDeviceLorawanMac>(loraNetDevice->GetMac());
        if (edMac)
        {
            edMac->SetDataRate(5); // DR5 = SF7 en EU868
        }
    }
}
    
        PointToPointHelper p2p;
        p2p.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
        p2p.SetChannelAttribute("Delay",   StringValue("2ms"));
        P2PGwRegistration_t gwRegistration;
        for (auto gw = gateways.Begin(); gw != gateways.End(); ++gw)
        {
            auto container       = p2p.Install(serverNode, *gw);
            auto serverP2PNetDev = DynamicCast<PointToPointNetDevice>(container.Get(0));
            gwRegistration.emplace_back(serverP2PNetDev, *gw);
        }
    
        NetworkServerHelper networkServerHelper;
        networkServerHelper.SetGatewaysP2P(gwRegistration);
        networkServerHelper.SetEndDevices(endDevices);
        networkServerHelper.Install(serverNode);
    
        Ptr<NetworkServer> nsApp =
            serverNode->GetApplication(0)->GetObject<NetworkServer>();
        nsApp->TraceConnectWithoutContext("ReceivedPacket",
            MakeCallback(&ReceiveAtNetworkServer));
    
        ForwarderHelper forwarderHelper;
        forwarderHelper.Install(gateways);
    
        // =========================================
        //  Configuration SigFox
        // =========================================
        
    NS_LOG_INFO("Setting up sigfox  channel...");
// =========================================
// Propagation : Modèle de perte Sigfox
// =========================================
auto makeSigfoxLoss = []() {
    auto l = CreateObject<LogDistancePropagationLossModel>();
    
           l->SetPathLossExponent(2.8);  
    
  
    l->SetReference(1.0, 31.2);   
    
    return l;
};

auto makeSigfoxDelay = []() {
    return CreateObject<ConstantSpeedPropagationDelayModel>();
};
Ptr<SigfoxChannel> sigfoxchannel = CreateObject<SigfoxChannel>(makeSigfoxLoss(), makeSigfoxDelay());
    
// =========================================
// Create the SigfoxPhyHelper
// =========================================
SigfoxPhyHelper sigfoxphyHelper = SigfoxPhyHelper();
sigfoxphyHelper.SetChannel(sigfoxchannel);

    // Create the SigfoxMacHelper
    SigfoxMacHelper sigfoxmacHelper = SigfoxMacHelper ();
    
    // Create the SigfoxHelper
    SigfoxHelper sigfoxhelper = SigfoxHelper ();
    //Create the ForwarderHelper
    SigFoxForwarderHelper sigfoxforHelper = SigFoxForwarderHelper ();
      // Configure and install gateway first
      sigfoxphyHelper.SetDeviceType(SigfoxPhyHelper::GW);
      sigfoxmacHelper.SetDeviceType(SigfoxMacHelper::GW);
     sigfoxGatewayNetDevices = sigfoxhelper.Install(sigfoxphyHelper, sigfoxmacHelper, sigfoxgateways);
    
      // Configure and install end devices
      sigfoxphyHelper.SetDeviceType(SigfoxPhyHelper::EP);
      sigfoxmacHelper.SetDeviceType(SigfoxMacHelper::EP);
     sigfoxEndDevicesNetDevices = sigfoxhelper.Install(sigfoxphyHelper, sigfoxmacHelper, sigfoxendDevices);
    
    
    for (uint32_t i = 0; i < sigfoxgateways.GetN(); ++i) {
        Ptr<Node> gwNode = sigfoxgateways.Get(i);
    
        if (gwNode->GetNDevices() == 0) {
            NS_LOG_WARN("Sigfox GW node " << gwNode->GetId() << " has no devices");
            continue;
        }
        Ptr<NetDevice> dev = sigfoxGatewayNetDevices.Get(i);
        if (!dev) {
            NS_LOG_WARN("Sigfox GW device(0) is null on node " << gwNode->GetId());
            continue;
        }
    
        Ptr<SigfoxNetDevice> sigDev = DynamicCast<SigfoxNetDevice>(dev);
        if (!sigDev) {
            NS_LOG_WARN("Not a SigfoxNetDevice on node " << gwNode->GetId());
            continue;
        }
    
        Ptr<GatewaySigfoxMac> gwMac = DynamicCast<GatewaySigfoxMac>(sigDev->GetMac());
        if (!gwMac) {
            NS_LOG_WARN("Failed to get GatewaySigfoxMac on node " << gwNode->GetId());
            continue;
        }
    
        gwMac->TraceConnect("ReceivedPacket", std::to_string(i),
                            MakeCallback(&OnPacketsigfoxRx));
        NS_LOG_UNCOND("Sigfox RX trace connected on GW node " << gwNode->GetId());
    }
    // ========== ÉTAPE 1 : Install P2P (avant InternetStack) ==========
    PointToPointHelper p2pSigfox;
p2pSigfox.SetDeviceAttribute("DataRate", StringValue("5Mbps")); 
p2pSigfox.SetChannelAttribute("Delay", StringValue("2ms"));
    
    
    NetDeviceContainer sigfoxP2PDevices; 
    for (auto gw = sigfoxgateways.Begin(); gw != sigfoxgateways.End(); ++gw) {
        NetDeviceContainer link = p2pSigfox.Install(serverNode, *gw);
        sigfoxP2PDevices.Add(link);    
    }
    
    // ========== Internet Stack  ==========
    InternetStackHelper internet;
    internet.Install(adhocNodes);
    internet.Install(apNode);
    internet.Install(sigfoxgateways); 
    
    // ========== ÉTAPE 2 : Assign IPs (après InternetStack) ==========
    Ipv4AddressHelper p2pAddr;
    p2pAddr.SetBase("10.3.1.0", "255.255.255.0");
    p2pAddr.Assign(sigfoxP2PDevices); 
    
    
         // -------------------------
        // Wi-Fi configuration
        // -------------------------


YansWifiChannelHelper wifiChannel;
wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
wifiChannel.AddPropagationLoss("ns3::LogDistancePropagationLossModel",
                               "Exponent", DoubleValue(2.4),
                               "ReferenceLoss", DoubleValue(43.4));


        
YansWifiPhyHelper wifiPhy;
wifiPhy.SetChannel(wifiChannel.Create());
wifiPhy.Set("TxPowerStart", DoubleValue(16.0));
wifiPhy.Set("TxPowerEnd", DoubleValue(16.0));
wifiPhy.Set("RxSensitivity", DoubleValue(-92.0));
    
WifiHelper wifi;
wifi.SetStandard(WIFI_STANDARD_80211ax);
wifi.SetRemoteStationManager("ns3::IdealWifiManager");
    
WifiMacHelper wifiMac;
wifiMac.SetType("ns3::ApWifiMac",
                 "Ssid", SsidValue(Ssid("smart-building-ssid")),
                "BeaconGeneration", BooleanValue(true));
        
 NetDeviceContainer apDevice = wifi.Install(wifiPhy, wifiMac, apNode);
    
// MAC for STAs (clients)
wifiMac.SetType("ns3::StaWifiMac",
                "Ssid", SsidValue(Ssid("smart-building-ssid")),
                "ActiveProbing", BooleanValue(false));
    
        // Create container for all STA nodes (all nodes including server)
 NodeContainer staNodes;
        for (uint32_t i = 0; i < nbreNode; i++) {
            staNodes.Add(adhocNodes.Get(i));
        }
        
        NetDeviceContainer staDevices = wifi.Install(wifiPhy, wifiMac, staNodes);
    
        // -------------------------
        // IP addressing
        // -------------------------
        Ipv4AddressHelper address;
       address.SetBase("10.1.0.0", "255.255.0.0");
        
        // Assign IP to STA devices
        Ipv4InterfaceContainer staInterfaces = address.Assign(staDevices);
        
        // Assign IP to AP device
        Ipv4InterfaceContainer apInterface = address.Assign(apDevice);
        
        // Store the server's WiFi interface for easy reference
        serverWifiInterface.Add(staInterfaces.Get(nbreNode - 1));

    
        
        // -------------------------
        // UDP server
        // -------------------------
       
      ApplicationContainer serverApps = InstallMultiAppUdpServers(serverNode);
    
    uint16_t sigfoxPort = 9002;
    UdpServerHelper sigfoxUdpServer(sigfoxPort);
    ApplicationContainer sigfoxServerApp = sigfoxUdpServer.Install(serverNode);
    sigfoxServerApp.Start(Seconds(1.0));
    sigfoxServerApp.Stop(Seconds(TotalTime));
    

    Ptr<UdpServer> sigfoxSrv = DynamicCast<UdpServer>(sigfoxServerApp.Get(0));
    if (sigfoxSrv) {
        sigfoxSrv->TraceConnectWithoutContext("RxWithAddresses",
                        MakeCallback(&TraceRxSigfoxServer)); // ✅ dédié Sigfox
    }
    
   
    Ipv4GlobalRoutingHelper::PopulateRoutingTables();
    
    
        // =========================================
        // Énergie
        // =========================================
        LiIonEnergySourceHelper liionSourceHelper;
        double initialEnergyJ = 26640.0;
        liionSourceHelper.Set("LiIonEnergySourceInitialEnergyJ", DoubleValue(initialEnergyJ));
        liionSourceHelper.Set("LiIonEnergyLowBatteryThreshold",  DoubleValue(0.10));
        energySources = liionSourceHelper.Install(adhocNodes);
    
        Ptr<UniformRandomVariable> rng = CreateObject<UniformRandomVariable>();
    
        for (uint32_t i = 0; i < energySources.GetN(); ++i)
        {
            Ptr<energy::LiIonEnergySource> src =
                DynamicCast<energy::LiIonEnergySource>(energySources.Get(i));
            if (src)
            {
                int steps = rng->GetInteger(1, 10);
                 double level = steps * 0.1;
                double actualEnergy = initialEnergyJ * level;
                src->SetInitialEnergy(actualEnergy);
                uint32_t nid = adhocNodes.Get(i)->GetId();
                nodeInitialEnergy[nid] = actualEnergy;
                
                NS_LOG_UNCOND("Node " << nid << " battery = " << (level * 100) << "%");
            }
        }

        LoraradioEnergyHelper.Set("StandbyCurrentA", DoubleValue(0.0016));
        LoraradioEnergyHelper.Set("TxCurrentA",      DoubleValue(0.120));
        LoraradioEnergyHelper.Set("SleepCurrentA",   DoubleValue(0.0000002));
        LoraradioEnergyHelper.Set("RxCurrentA",      DoubleValue(0.0108));
        LoraradioEnergyHelper.SetTxCurrentModel("ns3::ConstantLoraTxCurrentModel","TxCurrent", DoubleValue(0.120));
    
        sigfoxRadioEnergyHelper.Set("TxCurrentA",      DoubleValue(47.03e-3));
        sigfoxRadioEnergyHelper.Set("RxCurrentA",      DoubleValue(19.05e-3));
        sigfoxRadioEnergyHelper.Set("StandbyCurrentA", DoubleValue(19.05e-3));
        sigfoxRadioEnergyHelper.Set("SleepCurrentA",   DoubleValue(27.84e-6));
    
        wifiRadioEnergyHelper.Set("TxCurrentA",   DoubleValue(0.630));
        wifiRadioEnergyHelper.Set("RxCurrentA",   DoubleValue(0.289));
        wifiRadioEnergyHelper.Set("IdleCurrentA", DoubleValue(0.160));
        wifiRadioEnergyHelper.Set("SleepCurrentA",DoubleValue(0.280));
    
     
    
       
  // -------------------------
  // Mappage des adresses des dispositifs
  // -------------------------
        for (uint32_t i = 0; i < adhocNodes.GetN(); ++i)
        {
            Ptr<Node> node = adhocNodes.Get(i);
            Ptr<Ipv4> ipv4 = node->GetObject<Ipv4>();
    
            Ipv4Address wifiIp  = Ipv4Address("0.0.0.0");
            Ptr<NetDevice> wifiDev = staDevices.Get(i);
            uint32_t wifiIf = ipv4->GetInterfaceForDevice(wifiDev);
            if (wifiIf != uint32_t(-1))
            {
                wifiIp = ipv4->GetAddress(wifiIf, 0).GetLocal();
                ipToNodeInterface[wifiIp] = { node->GetId(), "WiFi" };
            }
        }

  for (uint32_t i = 0; i < endDevicesNetDevices.GetN(); i++) {
    Ptr<LoraNetDevice> device = DynamicCast<LoraNetDevice>(endDevicesNetDevices.Get(i));
    Ptr<EndDeviceLorawanMac> mac = DynamicCast<EndDeviceLorawanMac>(device->GetMac());
    LoraDeviceAddress devAddr = mac->GetDeviceAddress();
    uint32_t nodeId = adhocNodes.Get(i)->GetId();
    
    deviceAddressToNodeId[devAddr] = nodeId;
    
      }

   
const uint32_t nEnd  = nbreNode - 1;     // le dernier noeud est le serveur
const uint32_t nInit = std::min<uint32_t>(2, nEnd);
const double   tInit = 2.0;


Simulator::Schedule(Seconds(tInit), &ScheduleOneWave,
    adhocNodes, staDevices, endDevicesNetDevices, sigfoxEndDevicesNetDevices,
    energySources, serverWifiInterface.GetAddress(0),
    simulationEnd, nInit, Seconds(0), 0u);

// Planning NHPP pour les N-1-nInit noeuds restants
auto plan = BuildWaveSchedule(TotalTime, nEnd - nInit, nbreNode, tInit + 1.0);

uint32_t idx = nInit;
double lastT = 0.0;
for (const auto& w : plan) {
    Simulator::Schedule(Seconds(w.t), &ScheduleOneWave,
        adhocNodes, staDevices, endDevicesNetDevices, sigfoxEndDevicesNetDevices,
        energySources, serverWifiInterface.GetAddress(0),
        simulationEnd, w.size, Seconds(0), idx);
    idx += w.size;
    lastT = w.t;
}
std::cout << "[PLAN] waves=" << plan.size()
          << " nodes=" << idx << "/" << nEnd
          << " lastWave=" << lastT << " s\n";

   wifiFlowMonitor = flowmon.Install(adhocNodes);   
wifiFlowClassifier = DynamicCast<Ipv4FlowClassifier>(flowmon.GetClassifier()); 

    
     Simulator::Stop(Seconds(TotalTime));
    Simulator::Run();
    std::map<std::string,int> perApp;
for (auto &kv : nodeAppMap) perApp[kv.second]++;
std::cout << "Activated: " << nodeTechMap.size() << "\n";
for (auto &kv : perApp) std::cout << kv.first << ": " << kv.second << "\n";
   WriteNodeSummaryCsv(outFile); 
    Simulator::Destroy();
   
    return 0;
}
